use super::StaticOnce;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::panel_zone::{
    member_orientation, member_unit_axis, panel_joint_planes, select_panel_column,
    steel_panel_column_sections, vertical_panel_inclined_column_sections, MemberOrientation,
    PanelColumnSection, PanelStrengthBasis,
};
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use sepika_element::frame::member_load::LoadedFrameSection;
use sepika_math::solver::SolveError;

/// 仕口パネルのフランジ中心高さでの柱の荷重込み断面力。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SteelPanelColumnFaceForce {
    pub element: ElemId,
    pub position_mm: f64,
    /// パネル要素の解析応答を使う検定用の、引張正の柱軸力 [N]。
    pub axial_n: Result<f64, String>,
    /// i端側・j端側の順の局所 `[N,Qy,Qz,Mx,My,Mz]` [N, N·mm]。
    #[serde(default = "missing_face_forces")]
    pub forces: [Result<[f64; 6], String>; 2],
}

fn missing_face_forces() -> [Result<[f64; 6], String>; 2] {
    std::array::from_fn(|_| Err("仕口フランジ面の断面力が未取得です".into()))
}

pub(super) fn recovery_sections(
    model: &Model,
    adjacency: &NodeAdjacency,
) -> Vec<Vec<PanelColumnSection>> {
    let mut sections = vec![Vec::<PanelColumnSection>::new(); model.elements.len()];
    for node in &model.nodes {
        let members = || adjacency.elements_at(model, node.id);
        let columns: Vec<_> = members()
            .filter(|element| member_orientation(model, element) == Some(MemberOrientation::Column))
            .collect();
        if columns.len() != 2
            || members()
                .filter(|element| member_orientation(model, element).is_some())
                .any(|element| member_structure_kind(model, element) != StructureKind::S)
        {
            continue;
        }
        let Ok(adopted) = select_panel_column(model, node.id, &columns) else {
            continue;
        };
        let planes = panel_joint_planes(model, node.id, members());
        let inclined = member_unit_axis(model, adopted).is_some_and(|axis| {
            axis.iter().all(|value| value.is_finite())
                && (axis[0] != 0.0 || axis[1] != 0.0)
                && axis[2].abs() > sepika_core::panel_zone::PANEL_DIRECTION_TOL
        });
        for flange in planes
            .iter()
            .flat_map(|plane| &plane.beams)
            .filter_map(|beam| beam.flanges.as_ref().ok())
        {
            // 鉛直柱は従来の共通幾何・解析MS用の断面位置をそのまま使う。傾斜柱だけ、
            // 鉛直パネル仮定の材端力経路が使う実境界断面力を同じ荷重状態で回収する。
            let cuts = if inclined {
                vertical_panel_inclined_column_sections(
                    model,
                    node.id,
                    adopted.id,
                    *flange,
                    PanelStrengthBasis::Nominal,
                    members(),
                )
            } else {
                steel_panel_column_sections(
                    model,
                    node.id,
                    adopted.id,
                    *flange,
                    PanelStrengthBasis::Nominal,
                    members(),
                )
            };
            let Ok(cuts) = cuts else {
                continue;
            };
            for cut in cuts {
                let positions = &mut sections[cut.element_position];
                if !positions.iter().any(|p| p.position_mm == cut.position_mm) {
                    positions.push(cut);
                }
            }
        }
    }
    sections
}

pub(super) fn recover(
    cuts: &[PanelColumnSection],
    section: Option<&LoadedFrameSection>,
    result: &mut Vec<SteelPanelColumnFaceForce>,
) {
    result.extend(cuts.iter().map(|cut| {
        let qualify = |reason: String| {
            format!(
                "柱 ID {} の仕口フランジ位置 {} mm: {reason}",
                cut.element.0, cut.position_mm
            )
        };
        let axial_n = section
            .ok_or_else(|| "荷重込み断面力を回収できません".into())
            .and_then(|section| section.at_continuous_section_mm(cut.position_mm, cut.length_mm))
            .map(|force| force[0])
            .map_err(qualify);
        SteelPanelColumnFaceForce {
            element: cut.element,
            position_mm: cut.position_mm,
            axial_n,
            forces: [false, true].map(|right| {
                section
                    .ok_or_else(|| "荷重込み断面力を回収できません".into())
                    .and_then(|section| {
                        section.at_girder_check_end_mm(cut.position_mm, cut.length_mm, right)
                    })
                    .map_err(qualify)
            }),
        }
    }));
}

pub(super) fn superpose(
    terms: &[(&StaticOnce, f64)],
) -> Result<Vec<SteelPanelColumnFaceForce>, SolveError> {
    let nonzero = || terms.iter().filter(|(_, factor)| *factor != 0.0);
    let base = nonzero().next().or_else(|| {
        terms
            .iter()
            .find(|(res, _)| !res.steel_panel_column_face_forces.is_empty())
    });
    let mut result = base.map_or_else(Vec::new, |(res, _)| {
        res.steel_panel_column_face_forces.clone()
    });
    for cut in &mut result {
        if let Ok(value) = &mut cut.axial_n {
            *value = 0.0;
        }
        for side in cut.forces.iter_mut().flatten() {
            *side = [0.0; 6];
        }
    }
    for (response, factor) in nonzero() {
        if result.len() != response.steel_panel_column_face_forces.len() {
            return Err(SolveError::InvalidInput(
                "合成する結果間で仕口フランジ面の断面数が一致しません".into(),
            ));
        }
        for (cut, source) in result
            .iter_mut()
            .zip(&response.steel_panel_column_face_forces)
        {
            if cut.element != source.element || cut.position_mm != source.position_mm {
                return Err(SolveError::InvalidInput(
                    "合成する結果間で仕口フランジ面の柱または評価位置が一致しません".into(),
                ));
            }
            if let Ok(value) = cut.axial_n {
                cut.axial_n = source
                    .axial_n
                    .as_ref()
                    .map_err(Clone::clone)
                    .and_then(|current| {
                        let next = value + factor * current;
                        if next.is_finite() {
                            Ok(next)
                        } else {
                            Err(format!(
                                "柱 ID {} の合成フランジ面軸力が非有限です",
                                cut.element.0
                            ))
                        }
                    });
            }
            for (side, source) in cut.forces.iter_mut().zip(&source.forces) {
                if let Ok(values) = side {
                    *side = source.as_ref().map_err(Clone::clone).and_then(|current| {
                        let next = std::array::from_fn(|i| values[i] + factor * current[i]);
                        if next.iter().all(|value| value.is_finite()) {
                            Ok(next)
                        } else {
                            Err(format!(
                                "柱 ID {} の合成仕口フランジ面断面力が非有限です",
                                cut.element.0
                            ))
                        }
                    });
                }
            }
        }
    }
    Ok(result)
}
