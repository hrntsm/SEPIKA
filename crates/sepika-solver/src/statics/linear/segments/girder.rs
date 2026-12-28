use super::*;
use crate::common::assemble::member_load_frame;
use crate::statics::linear::{rc_column_faces, steel_panel_faces};
use crate::statics::linear::{recover_girder_column_faces, MemberForces, NodeAdjacency};
use sepika_element::frame::member_load::member_load_direction_in_frame;
use sepika_element::frame::member_load::{verified_girder_section_response, MomentJump};

/// 元材の検定専用。取付点の伝達力は応力回復だけに使い、再載荷しない。
pub struct GirderCase {
    pub response: StaticOnce,
    pub transfers: Vec<MemberLoad>,
    pub moments: HashMap<ElemId, Vec<MomentJump>>,
}

type CaseResults = Vec<(LoadCaseId, Result<GirderCase, String>)>;

impl SegmentSolver {
    /// 同じ準備済みモデルで各ケースを解き、指定した全長比で元材の応力を返す。
    /// 元材の部材荷重と取付点の集中力・モーメントで全区間の6成分を再現できないケースはエラー。
    pub fn girder_cases(
        input: &Model,
        positions: &HashMap<ElemId, Vec<f64>>,
    ) -> Result<CaseResults, SolveError> {
        let mut solver = Self::new(input)?;
        let adjacency = NodeAdjacency::primary_frame(input);
        let mut results = Vec::new();
        for case in &input.load_cases {
            let result = solver
                .solve_cases(&case.name, &[(case.id, 1.)])
                .map_err(|e| format!("{e:?}"))
                .and_then(|_| solver.project_case(input, &adjacency, case, positions));
            results.push((case.id, result));
        }
        Ok(results)
    }

    fn project_case(
        &mut self,
        input: &Model,
        adjacency: &NodeAdjacency,
        case: &LoadCase,
        positions: &HashMap<ElemId, Vec<f64>>,
    ) -> Result<GirderCase, String> {
        let mut response = self
            .cases
            .remove(&case.id)
            .ok_or("荷重ケースの区間応答がありません")?;
        let mut transfers = Vec::new();
        let mut moments = HashMap::new();
        let mut forces: HashMap<_, _> = std::mem::take(&mut response.member_forces)
            .into_iter()
            .collect();
        let mut loads = HashMap::<_, Vec<_>>::new();
        let mut original = HashMap::<_, Vec<_>>::new();
        for load in &case.member {
            original.entry(load.elem).or_default().push((1., load));
        }
        for load in &self.mesh.model.load_case(case.id).unwrap().member {
            loads.entry(load.elem).or_default().push((1., load));
        }
        let keep = |id: &ElemId| id.index() < input.elements.len() && !positions.contains_key(id);
        response
            .girder_column_face_forces
            .retain(|(id, _)| keep(id));
        response
            .steel_panel_girder_face_forces
            .retain(|(id, _)| keep(id));
        restore_column_ends(&mut response.column_end_horizontal_forces, &self.mesh.parts)?;
        restore_column_ends(&mut response.column_end_axial_forces, &self.mesh.parts)?;
        response.rc_column_face_forces.retain(|(id, _)| keep(id));
        response
            .steel_panel_column_face_forces
            .retain(|face| keep(&face.element));
        let panel_sections = steel_panel_faces::recovery_sections(input, adjacency);
        for (&id, parts) in &self.mesh.parts {
            if parts.len() == 1 && !positions.contains_key(&id) {
                continue;
            }
            let elem = &input.elements[id.index()];
            let length_mm = input.member_length(elem);
            let brace = elem.kind == ElementKind::Brace;
            let mut stations = if brace {
                vec![0., 0.5, 1.]
            } else {
                BeamElement::try_new(elem, input)?.eval_sections
            };
            let rc_faces =
                sepika_core::face_distance::rc_column_check_faces(input, elem, adjacency)
                    .filter(|g| g.ends.iter().any(Option::is_some));
            if let Some(faces) = &rc_faces {
                faces.add_outer_stations(length_mm, &mut stations);
            }
            stations.extend(
                positions
                    .get(&id)
                    .ok_or("分割した部材の検定位置がありません")?,
            );
            stations.sort_by(f64::total_cmp);
            stations.dedup();
            let mut at = Vec::new();
            let mut right_cuts = Vec::new();
            let mut previous: Option<[f64; 6]> = None;
            let mut jumps = Vec::new();
            let start = transfers.len();
            let (axis, _) = member_load_frame(input, elem).ok_or("元材の実材軸がありません")?;
            let axis = &axis;
            for part in parts {
                let truss;
                let (frame, size_mm) = if brace {
                    truss = member_load_frame(
                        &self.mesh.model,
                        &self.mesh.model.elements[part.id.index()],
                    )
                    .ok_or("ブレースの実材軸がありません")?;
                    &truss
                } else {
                    self.frames
                        .get(&part.id)
                        .ok_or("解析区間の実材軸がありません")?
                };
                if axis
                    .rot
                    .iter()
                    .flatten()
                    .zip(frame.rot.iter().flatten())
                    .any(|(a, b)| (a - b).abs() > 1e-12)
                {
                    return Err(format!("部材 #{} の区間で材軸方向が一致しません", id.0));
                }
                let f = forces
                    .remove(&part.id)
                    .ok_or("部材の区間応力がありません")?;
                let part_loads = loads.get(&part.id).map_or(&[][..], Vec::as_slice);
                let local = section_response(frame, *size_mm, part_loads, &f, &[], brace)?;
                let [lo, hi] = part.segment.range_mm;
                let x_mm = lo / length_mm * length_mm;
                right_cuts.push((x_mm, local.at_girder_check_end_mm(0., *size_mm, true)?));
                if let Some(left) = previous {
                    let right = local.at(0.)?;
                    add_transfer(&mut transfers, id, axis, x_mm, left, right);
                    jumps.push(MomentJump {
                        x_mm,
                        delta_nmm: std::array::from_fn(|k| right[3 + k] - left[3 + k]),
                    });
                }
                // 元からある集中荷重は手前の区間に載っている。荷重通過後との差だけが節点からの伝達分。
                previous = Some(local.at_girder_check_end_mm(*size_mm, *size_mm, true)?);
                for &xi in &stations {
                    if (xi > lo / length_mm || xi == 0. && lo == 0.) && xi <= hi / length_mm {
                        let x_mm = if xi == hi / length_mm {
                            *size_mm
                        } else {
                            xi * length_mm - lo
                        };
                        at.push((xi, local.at_girder_check_end_mm(x_mm, *size_mm, false)?));
                    }
                }
            }
            if at.len() != stations.len() {
                return Err(format!("部材 #{} の検定断面を一意に特定できません", id.0));
            }
            let mf = MemberForces { at };
            let mut all = original.remove(&id).unwrap_or_default();
            all.extend(transfers[start..].iter().map(|load| (1., load)));
            right_cuts.push((length_mm, previous.ok_or("部材のj端の応力がありません")?));
            let full = section_response(axis, length_mm, &all, &mf, &jumps, brace)
                .and_then(|section| {
                    section.verify_right_cuts_mm(&right_cuts)?;
                    Ok(section)
                })
                .map_err(|e| format!("部材 #{} の全長の釣合いを確認できません。{e}", id.0))?;
            if !jumps.is_empty() {
                moments.insert(id, jumps);
            }
            if let Some(faces) = rc_faces {
                response
                    .rc_column_face_forces
                    .push((id, rc_column_faces::recover(faces.ends, Some(&full))));
            }
            steel_panel_faces::recover(
                &panel_sections[id.index()],
                Some(&full),
                &mut response.steel_panel_column_face_forces,
            );
            recover_girder_column_faces(
                input,
                elem,
                adjacency,
                Some(&full),
                &mut response.girder_column_face_forces,
                &mut response.steel_panel_girder_face_forces,
            );
            response.member_forces.push((id, mf));
        }
        response.member_forces.extend(forces);
        response.member_forces.sort_by_key(|row| row.0);
        Ok(GirderCase {
            response,
            transfers,
            moments,
        })
    }
}

fn restore_column_ends<T: Copy>(
    rows: &mut Vec<(ElemId, Result<[T; 2], String>)>,
    parts: &BTreeMap<ElemId, Vec<PreparedSegment>>,
) -> Result<(), String> {
    // 全長照合用の分布は i 端から積分するため、j 端の節点力は最終区間の実応答から取る。
    let mut ends: HashMap<_, _> = std::mem::take(rows).into_iter().collect();
    for (&member, spans) in parts {
        let Some(first) = ends.remove(&member) else {
            continue;
        };
        let value = if spans.len() == 1 {
            first
        } else {
            let last = ends
                .remove(&spans.last().unwrap().id)
                .ok_or_else(|| format!("柱 #{} の最終区間の材端力がありません", member.0))?;
            first.and_then(|i| last.map(|j| [i[0], j[1]]))
        };
        rows.push((member, value));
    }
    Ok(())
}

fn section_response(
    axis: &LocalFrame,
    length_mm: f64,
    loads: &[(f64, &MemberLoad)],
    forces: &MemberForces,
    jumps: &[MomentJump],
    brace: bool,
) -> Result<LoadedFrameSection, String> {
    if !brace {
        return verified_girder_section_response(axis, length_mm, loads, forces, jumps);
    }
    // トラスの直交荷重は節点で負担済み。断面力の釣合いに曲げ・せん断を発生させない。
    let axial: Vec<_> = loads
        .iter()
        .map(|&(factor, load)| {
            let ratio = member_load_direction_in_frame(load.dir, axis)[0];
            MemberLoad::auto(load.elem, axis.rot[0], load.kind.scaled(factor * ratio))
        })
        .collect();
    let projected: Vec<_> = axial.iter().map(|l| (1., l)).collect();
    verified_girder_section_response(axis, length_mm, &projected, forces, jumps)
}

fn add_transfer(
    out: &mut Vec<MemberLoad>,
    elem: ElemId,
    frame: &LocalFrame,
    a: f64,
    left: [f64; 6],
    right: [f64; 6],
) {
    // N は引張正。Qy, Qz は荷重の局所成分と同符号で増加する。
    for (dir, p) in
        frame
            .rot
            .into_iter()
            .zip([left[0] - right[0], right[1] - left[1], right[2] - left[2]])
    {
        if p != 0. {
            out.push(MemberLoad::auto(elem, dir, MemberLoadKind::Point { a, p }));
        }
    }
}
