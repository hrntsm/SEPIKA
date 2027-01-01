use super::*;
use crate::section_shape::SectionShape;
use std::collections::BTreeMap;

/// 検証済みの大梁の外端条件と実材軸上の位置 \[mm\]。単独の大梁は開始位置 0。
pub struct GirderProfileSpan {
    pub outer: [ElemId; 2],
    pub ends: [Option<ResolvedGirderEnd>; 2],
    pub start_mm: f64,
    pub length_mm: f64,
}

impl Model {
    pub fn girder_profile_span(
        &self,
        id: ElemId,
        profiles: &BTreeMap<ElemId, [Option<ResolvedGirderEnd>; 2]>,
    ) -> GirderProfileSpan {
        let (outer, start_mm, length_mm) = if let Some(run) = self.girder_run(id) {
            let start = run
                .members
                .iter()
                .take_while(|&&m| m != id)
                .map(|m| self.member_length(&self.elements[m.index()]))
                .sum();
            (
                [run.members[0], *run.members.last().unwrap()],
                start,
                run.length_mm(self),
            )
        } else {
            ([id, id], 0., self.member_length(&self.elements[id.index()]))
        };
        GirderProfileSpan {
            outer,
            ends: std::array::from_fn(|side| profiles.get(&outer[side]).and_then(|p| p[side])),
            start_mm,
            length_mm,
        }
    }

    /// 端部断面を展開した作業モデルに、各材の指定位置と取付位置 ξ の検定用断面を追加する。
    pub fn prepare_run_sections(
        &mut self,
        stations: &[f64],
        attachments: &std::collections::HashMap<ElemId, Vec<f64>>,
    ) -> Result<(), String> {
        if self.girder_runs.is_empty() {
            return Ok(());
        }
        if stations.first() != Some(&0.)
            || stations.last() != Some(&1.)
            || stations
                .windows(2)
                .any(|p| !p[0].is_finite() || p[0] >= p[1])
        {
            return Err("一本材の照査位置は両端を含む昇順で指定してください".into());
        }
        let profiles = self.resolve_girder_profiles()?;
        self.girder_run_checks.clear();
        for run in &self.girder_runs {
            let span = self.girder_profile_span(run.members[0], &profiles);
            if span.ends == [None; 2] {
                continue;
            }
            let center = self.elements[run.members[0].index()]
                .section
                .ok_or("一本材の中央断面がありません")?;
            let outer: [SectionId; 2] = std::array::from_fn(|i| {
                self.member_end_sections(span.outer[i])[i].unwrap_or(center)
            });
            let mut start_mm = 0.;
            let mut previous = None;
            for &id in &run.members {
                let len_mm = self.member_length(&self.elements[id.index()]);
                let mut points = stations.to_vec();
                if let Some(extra) = attachments.get(&id) {
                    if extra.iter().any(|x| !(0.0..=1.).contains(x)) {
                        return Err("一本材の取付位置が範囲外です".into());
                    }
                    points.extend_from_slice(extra);
                    points.sort_by(f64::total_cmp);
                    points.dedup();
                }
                let mut checks = Vec::new();
                for xi in points {
                    if xi == 0. {
                        if let Some(shared) = previous {
                            checks.push((xi, shared));
                            continue;
                        }
                    }
                    let mut section = center;
                    let x_mm = start_mm + xi * len_mm;
                    for (side, dist_mm) in [x_mm, span.length_mm - x_mm].into_iter().enumerate() {
                        let Some(end) = span.ends[side] else {
                            if dist_mm <= 0. {
                                section = outer[side]
                            }
                            continue;
                        };
                        if dist_mm <= end.origin_mm + end.constant_mm {
                            section = outer[side];
                        } else if dist_mm < end.extent_mm() && outer[side] != center {
                            let t = (end.extent_mm() - dist_mm) / end.haunch_mm;
                            let next = SectionId(self.sections.len() as u32);
                            let sec = haunch_section(
                                &self.sections[center.index()],
                                &self.sections[outer[side].index()],
                                t,
                                next,
                            ).map_err(|err|{
                                format!("一本材の i端から {x_mm:.3} mm（部材 #{}）のハンチ断面を算定できません　{err}",id.0)
                            })?;
                            self.sections.push(sec);
                            section = next;
                        }
                    }
                    checks.push((xi, section));
                    previous = Some(section);
                }
                self.girder_run_checks.insert(id, checks);
                start_mm += len_mm;
            }
        }
        Ok(())
    }
}

fn haunch_section(
    center: &Section,
    end: &Section,
    t: f64,
    id: SectionId,
) -> Result<Section, String> {
    let mut shape = center.shape.clone().ok_or("中央断面の形状がありません")?;
    match (&mut shape, &end.shape) {
        (
            SectionShape::SteelH { height, width, .. },
            Some(SectionShape::SteelH {
                height: h,
                width: w,
                ..
            }),
        )
        | (
            SectionShape::SteelBox { height, width, .. },
            Some(SectionShape::SteelBox {
                height: h,
                width: w,
                ..
            }),
        ) => {
            *height += (*h - *height) * t;
            *width += (*w - *width) * t;
        }
        _ if center.shape == end.shape => {}
        _ => return Err("同種のH形鋼・角形鋼管に限ります".into()),
    }
    let mut section = shape.input_section(id, format!("{}（ハンチ{}）", center.name, id.0))?;
    section.frame_use = center.frame_use;
    section.material = center.material;
    section.ensure_properties_resolved()?;
    Ok(section)
}
