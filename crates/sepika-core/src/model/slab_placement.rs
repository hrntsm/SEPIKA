use super::*;
use crate::geom::vec3;

/// 床板の実配置。座標・実厚は mm、境界は上面の頂点順。
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedSlabPlacement {
    pub slab: SlabId,
    pub reference_story: StoryId,
    pub top_z_mm: f64,
    pub bottom_z_mm: f64,
    pub thickness_mm: f64,
    pub top_boundary: Vec<[f64; 3]>,
    pub support_boundary: Vec<SupportBoundary>,
}

impl Model {
    /// 指定基準と偏心から床板上面の Z 座標 \[mm\] を解決する。
    pub fn slab_top_z_mm(&self, id: SlabId) -> Result<f64, String> {
        let slab = self.slab(id).ok_or("床板がありません")?;
        self.slab_top_and_story(slab, None)
            .map(|(_, top_z_mm)| top_z_mm)
    }

    fn slab_top_and_story(
        &self,
        slab: &Slab,
        region: Option<&FloorPlateAssignmentRegion>,
    ) -> Result<(StoryId, f64), String> {
        let reference = slab.reference_story.ok_or("基準階: 未入力です")?;
        let story = self
            .stories
            .iter()
            .find(|s| s.id == reference)
            .ok_or("基準階: 参照先がありません")?;
        let base_mm = match slab.plate.datum {
            SlabDatum::Fl => story.fl_mm().ok_or("FL: 未入力または非有限です")?,
            SlabDatum::Sl => story.sl_mm().ok_or("SL: 未入力または非有限です")?,
            SlabDatum::Beam(support) => {
                let region = region
                    .or_else(|| self.slab_assignment_region(slab.id))
                    .ok_or("床板割当領域がありません")?;
                self.slab_beam_top_mm(region, support)?
            }
        };
        let dz_mm = slab
            .vertical_eccentricity_mm
            .filter(|v| v.is_finite())
            .ok_or("鉛直偏心: 未入力または非有限です")?;
        let top_z_mm = base_mm + dz_mm;
        if !top_z_mm.is_finite() {
            return Err("上面・下面Z: 導出座標が非有限です".into());
        }
        Ok((reference, top_z_mm))
    }

    fn slab_beam_top_mm(
        &self,
        region: &FloorPlateAssignmentRegion,
        support: SupportMemberId,
    ) -> Result<f64, String> {
        let (beam, _) = self.slab_contact_placement(support)?;
        let length = crate::geom::vec3::dist(beam.actual_ends[0], beam.actual_ends[1]);
        if let SupportMemberId::Primary(member) = support {
            let profiles = self.resolve_girder_profiles()?;
            let span = self.girder_profile_span(member, &profiles);
            let ends: [Option<_>; 2] =
                std::array::from_fn(|i| self.member_end_sections(span.outer[i])[i]);
            for (side, section) in ends.iter().enumerate() {
                let rule = span.ends[side];
                let different =
                    section.is_some_and(|s| Some(s) != self.elements[member.index()].section);
                let Some(end) = rule else {
                    if different {
                        return Err("梁上端基準には端部の断面長さが必要です".into());
                    }
                    continue;
                };
                let rule = &self.girder_profiles[end.rule];
                if rule.alignment == ProfileAlignment::Top || (!different && rule.shape.is_none()) {
                    continue;
                }
                if region
                    .boundary
                    .iter()
                    .filter(|e| e.support == support)
                    .any(|e| {
                        let [a, b] = e.span;
                        let offset = if side == 0 { a.min(b) } else { 1. - a.max(b) };
                        let start_mm = if side == 0 {
                            span.start_mm
                        } else {
                            span.length_mm - span.start_mm - length
                        };
                        start_mm + offset * length < end.extent_mm()
                    })
                {
                    return Err("上端揃えでない変断面区間の梁上端を確認できません。FL または SL を指定してください".into());
                }
            }
        }
        let mut result: Option<f64> = None;
        for edge in region.boundary.iter().filter(|e| e.support == support) {
            let [a, b] = edge.span;
            let (lo, hi) = (a.min(b) * length, a.max(b) * length);
            let mut cuts = beam.top_surface_breaks_mm()?;
            cuts.retain(|x| *x > lo && *x < hi);
            cuts.insert(0, lo);
            cuts.push(hi);
            for w in cuts.windows(2) {
                for z in beam.top_surface_on_interval_mm([w[0], w[1]])? {
                    if result.is_some_and(|v| (v - z).abs() > 1e-6) {
                        return Err("支持区間内の梁上端が一定ではありません".into());
                    }
                    result.get_or_insert(z);
                }
            }
        }
        result.ok_or_else(|| "指定した梁が床板を支持していません".into())
    }

    /// 指定基準と個別偏心から床板実配置を解決する。欠落・参照切れ・不正値は床板ID付きエラー。
    pub fn resolved_slab_placement(&self, id: SlabId) -> Result<ResolvedSlabPlacement, String> {
        self.resolve_slab_placement(id, self.slab_assignment_region(id))
    }

    fn resolve_slab_placement(
        &self,
        id: SlabId,
        region: Option<&FloorPlateAssignmentRegion>,
    ) -> Result<ResolvedSlabPlacement, String> {
        let fail = |field: &str, reason: &str| format!("床板 {}: {field}: {reason}", id.0);
        let slab = self
            .slab(id)
            .ok_or_else(|| fail("床板", "参照先がありません"))?;
        let (reference_story, top_z_mm) = self
            .slab_top_and_story(slab, region)
            .map_err(|e| format!("床板 {}: {e}", id.0))?;
        let section_id = slab.section().ok_or_else(|| fail("床断面", "未割当です"))?;
        let section = self
            .sections
            .iter()
            .find(|s| s.id == section_id)
            .ok_or_else(|| fail("床断面", "参照先がありません"))?;
        let thickness_mm = section
            .thickness
            .filter(|v| v.is_finite() && *v > 0.0)
            .ok_or_else(|| fail("実板厚", "未入力、非有限または0以下です"))?;
        let bottom_z_mm = top_z_mm - thickness_mm;
        if !top_z_mm.is_finite() || !bottom_z_mm.is_finite() {
            return Err(fail("上面・下面Z", "導出座標が非有限です"));
        }
        let region = region.ok_or_else(|| fail("平面位置", "割当領域がありません"))?;
        let segments = self
            .support_boundary_segments(&region.boundary)
            .ok_or_else(|| fail("平面位置", "支持部材を解決できません"))?;
        if !super::support_axis::closed_in_xy(&segments) {
            return Err(fail("平面位置", "支持区間のXY境界が閉じていません"));
        }
        if !region
            .boundary
            .iter()
            .flat_map(|edge| edge.span)
            .all(|t| t.is_finite() && (0.0..=1.0).contains(&t))
        {
            return Err(fail("平面位置", "支持部材・区間を解決できません"));
        }
        let mut top_boundary: Vec<_> = segments.into_iter().map(|(start, _)| start).collect();
        if top_boundary.len() < 3 || !top_boundary.iter().flatten().all(|v| v.is_finite()) {
            return Err(fail("平面位置", "境界が不足または非有限です"));
        }
        for p in &mut top_boundary {
            p[2] = top_z_mm;
        }
        let xy: Vec<_> = top_boundary.iter().map(|p| [p[0], p[1]]).collect();
        crate::geom::polygon::triangulate_simple(&xy).map_err(|reason| fail("平面位置", reason))?;
        Ok(ResolvedSlabPlacement {
            slab: id,
            reference_story,
            top_z_mm,
            bottom_z_mm,
            thickness_mm,
            top_boundary,
            support_boundary: region.boundary.clone(),
        })
    }

    /// 全床板の実配置を検査する。版なし・未設定領域は床板実体を持たない。
    pub fn validate_slab_placements(&self) -> Result<(), String> {
        let assigned = self
            .floor_assignment_regions
            .regions
            .iter()
            .filter_map(|region| region.assignment.plate().map(|id| (id, Some(region))));
        let slabs = self.slabs.iter().map(|slab| (slab.id, None));
        let mut validated = std::collections::HashSet::with_capacity(self.slabs.len());
        for (id, region) in assigned.chain(slabs) {
            if validated.insert(id) {
                self.resolve_slab_placement(id, region)?;
            }
        }
        Ok(())
    }

    fn support_displacement(
        &self,
        support: SupportMemberId,
        t: f64,
        coord_of: &impl Fn(NodeId) -> Option<[f64; 3]>,
        visiting: &mut std::collections::HashSet<SecondaryMemberId>,
    ) -> Option<[f64; 3]> {
        match support {
            SupportMemberId::Primary(id) => {
                let e = self.element(id)?;
                let displacement = |id| {
                    let p = coord_of(id)?;
                    let original = self.node(id)?.coord;
                    Some(vec3::sub(p, original))
                };
                Some(vec3::lerp(
                    displacement(*e.nodes.first()?)?,
                    displacement(*e.nodes.last()?)?,
                    t,
                ))
            }
            SupportMemberId::Secondary(id) => {
                if !visiting.insert(id) {
                    return None;
                }
                let SecondaryMemberEnds::Supported([a, b]) = self.secondary_member(id)?.ends else {
                    return None;
                };
                let da = self.support_displacement(a.support, a.position, coord_of, visiting)?;
                let db = self.support_displacement(b.support, b.position, coord_of, visiting)?;
                visiting.remove(&id);
                Some(vec3::lerp(da, db, t))
            }
        }
    }
}

impl Slab {
    /// 床上面の未変形境界 `[mm]`。実配置を解決できなければ `None`。
    pub fn surface_coords(&self, model: &Model) -> Option<Vec<[f64; 3]>> {
        Some(model.resolved_slab_placement(self.id).ok()?.top_boundary)
    }

    /// 床上面へ支持点の変位を一度だけ加えた表示境界 `[mm]`。未解決・非有限は `None`。
    pub fn surface_coords_with(
        &self,
        model: &Model,
        coord_of: impl Fn(NodeId) -> Option<[f64; 3]>,
    ) -> Option<Vec<[f64; 3]>> {
        let placement = model.resolved_slab_placement(self.id).ok()?;
        let mut points = placement.top_boundary;
        for (p, edge) in points.iter_mut().zip(placement.support_boundary) {
            let d = model.support_displacement(
                edge.support,
                edge.span[0],
                &coord_of,
                &mut Default::default(),
            )?;
            *p = vec3::add(*p, d);
        }
        points
            .iter()
            .flatten()
            .all(|v| v.is_finite())
            .then_some(points)
    }
}
