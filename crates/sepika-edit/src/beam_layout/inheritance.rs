use super::*;

struct Area {
    id: FloorPlateAssignmentRegionId,
    points: Vec<[f64; 2]>,
    z_mm: f64,
    assigned: PlateAssignment<SlabId>,
}

fn areas(m: &Model, other: &Model, changed: &HashSet<BeamId>) -> Result<Vec<Area>, String> {
    m.floor_assignment_regions
        .regions
        .iter()
        .filter(|r| {
            other.floor_assignment_region(r.id).is_none()
                || r.boundary.iter().any(
                    |e| matches!(e.support,SupportMemberId::Secondary(id) if changed.contains(&id)),
                )
        })
        .map(|r| {
            let p = m
                .floor_assignment_region_coords(r.id)
                .ok_or("床板の境界を取得できません")?;
            if p.len() < 3 {
                return Err("床板の外形が成立しません".into());
            }
            Ok(Area {
                id: r.id,
                z_mm: p[0][2],
                points: p.iter().map(|p| [p[0], p[1]]).collect(),
                assigned: r.assignment,
            })
        })
        .collect()
}

fn source(m: &Model, r: &Area) -> Result<PlateAssignment<Slab>, String> {
    use PlateAssignment::*;
    Ok(match r.assigned {
        Plate(id) => {
            let mut s = m.slab(id).ok_or("分割元の床板がありません")?.clone();
            if s.plate.fixed_reinforcement.is_some() || s.plate.top_reinforcement.is_some() {
                return Err(format!(
                    "床板 {} の床配筋・上端実配筋を確認し、解除してから配置してください",
                    id.0
                ));
            }
            if s.plate.method == DistributionMethod::OneWay && s.plate.one_way.is_none() {
                return Err(format!("床板 {} の一方向伝達方向を明示してください", id.0));
            }
            s.id = SlabId(0);
            Plate(s)
        }
        NoPlate => NoPlate,
        Unset => Unset,
    })
}

pub(super) fn rebuild(
    before: &Model,
    m: &mut Model,
    changed: &HashSet<BeamId>,
) -> Result<(), String> {
    if !before.orphan_plate_loss().slabs.is_empty() {
        return Err("割当領域のない床板を確認してください".into());
    }
    // 再走査が境界の変わった床板を孤立版として拒否するため、対応が確定するまで元の版を退避する。
    let slabs = std::mem::take(&mut m.slabs);
    if let Some(e) = m.rebuild_floor_assignment_regions().rejection {
        return Err(e);
    }
    m.slabs = slabs;
    for id in changed {
        let count = m
            .floor_assignment_regions
            .regions
            .iter()
            .filter(|r| {
                r.boundary
                    .iter()
                    .any(|b| b.support == SupportMemberId::Secondary(*id))
            })
            .count();
        if count < 2 {
            return Err(format!("小梁 B{} の両側に床板割当領域が成立しません", id.0));
        }
    }
    let old = areas(before, m, changed)?;
    let new = areas(m, before, changed)?;
    let mut covered = vec![0.; old.len()];
    let mut used = HashSet::new();
    for dest in &new {
        let mut picked = None;
        let mut total = 0.;
        for (i, src) in old.iter().enumerate() {
            if (src.z_mm - dest.z_mm).abs() > sepika_core::geom::LEVEL_TOL_MM {
                continue;
            }
            let area = polygon::intersection_area(&src.points, &dest.points);
            if area <= 1e-6 {
                continue;
            }
            covered[i] += area;
            total += area;
            let spec = source(before, src)?;
            if let Some((prev, prev_spec)) = &picked {
                if *prev_spec != spec {
                    return Err(format!(
                        "床板割当領域 {} と {} の仕様が異なります。統一してから再配置してください",
                        prev, src.id.0
                    ));
                }
            } else {
                picked = Some((src.id.0, spec))
            }
        }
        let Some((from, spec)) = picked else { continue };
        check_area(dest, total)?;
        let assignment = match spec {
            PlateAssignment::Plate(mut slab) => {
                let id = before
                    .floor_assignment_region(FloorPlateAssignmentRegionId(from))
                    .and_then(|r| r.assignment.plate())
                    .ok_or("元の床板がありません")?;
                if used.insert(id) {
                    PlateAssignment::Plate(id)
                } else {
                    slab.id = SlabId(m.slabs.len() as u32);
                    for f in &mut m.floor_regions {
                        if f.slab_ids.contains(&id) {
                            f.slab_ids.push(slab.id)
                        }
                    }
                    let new_id = slab.id;
                    m.slabs.push(slab);
                    PlateAssignment::Plate(new_id)
                }
            }
            PlateAssignment::NoPlate => PlateAssignment::NoPlate,
            PlateAssignment::Unset => PlateAssignment::Unset,
        };
        m.floor_assignment_regions
            .get_mut(dest.id)
            .ok_or("床板割当領域がありません")?
            .assignment = assignment;
    }
    for (area, actual) in old.iter().zip(covered) {
        check_area(area, actual)?
    }
    let keep: HashSet<_> = m
        .floor_assignment_regions
        .regions
        .iter()
        .filter_map(|r| r.assignment.plate())
        .collect();
    m.retain_slabs(|s| keep.contains(&s.id));
    m.validate_assignment_region_identity()
}

fn check_area(area: &Area, actual: f64) -> Result<(), String> {
    let expected = polygon::area(&area.points);
    if expected <= 0. || !actual.is_finite() || (expected - actual).abs() > 1e-7 * expected {
        return Err(format!(
            "床板割当領域 {} の分割前後の面積が一致しません",
            area.id.0
        ));
    }
    Ok(())
}
