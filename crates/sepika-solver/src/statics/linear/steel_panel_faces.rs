use super::StaticOnce;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::panel_zone::{
    member_orientation, panel_joint_planes, steel_panel_face_sections, MemberOrientation,
    PanelColumnSection,
};
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use sepika_element::frame::member_load::LoadedFrameSection;
use sepika_math::solver::SolveError;

/// 仕口パネルのフランジ中心高さでの柱の荷重込み断面力。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SteelPanelColumnFaceForce {
    pub element: ElemId,
    pub position_mm: f64,
    /// パネル要素の解析応答を使う検定用の、引張正の柱軸力 \[N\]。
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
        let columns = members()
            .filter(|element| member_orientation(model, element) == Some(MemberOrientation::Column))
            .count();
        if !(1..=2).contains(&columns)
            || members()
                .filter(|element| member_orientation(model, element).is_some())
                .any(|element| member_structure_kind(model, element) != StructureKind::S)
        {
            continue;
        }
        let planes = panel_joint_planes(model, node.id, members());
        for flange in planes
            .iter()
            .flat_map(|plane| &plane.beams)
            .filter_map(|beam| beam.flanges.as_ref().ok())
        {
            let cuts = steel_panel_face_sections(model, node.id, *flange, members());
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
    for (response, _) in nonzero() {
        if result.len() != response.steel_panel_column_face_forces.len() {
            return Err(SolveError::InvalidInput(
                "合成する結果間で仕口フランジ面の断面数が一致しません".into(),
            ));
        }
        for (cut, source) in result.iter().zip(&response.steel_panel_column_face_forces) {
            if cut.element != source.element || cut.position_mm != source.position_mm {
                return Err(SolveError::InvalidInput(
                    "合成する結果間で仕口フランジ面の柱または評価位置が一致しません".into(),
                ));
            }
        }
    }
    for (i, cut) in result.iter_mut().enumerate() {
        let rows = nonzero().map(|(res, k)| (&res.steel_panel_column_face_forces[i], *k));
        if cut.axial_n.is_ok() {
            cut.axial_n = super::weighted::checked(
                rows.clone().map(|(src, k)| {
                    src.axial_n
                        .as_ref()
                        .map(|&v| ([v], k))
                        .map_err(Clone::clone)
                }),
                || format!("柱 ID {} の合成フランジ面軸力が非有限です", cut.element.0),
            )
            .map(|[n]| n);
        }
        for (side, forces) in cut.forces.iter_mut().enumerate() {
            if forces.is_ok() {
                *forces = super::weighted::checked(
                    rows.clone().map(|(src, k)| {
                        src.forces[side]
                            .as_ref()
                            .map(|&v| (v, k))
                            .map_err(Clone::clone)
                    }),
                    || {
                        format!(
                            "柱 ID {} の合成仕口フランジ面断面力が非有限です",
                            cut.element.0
                        )
                    },
                );
            }
        }
    }
    Ok(result)
}
