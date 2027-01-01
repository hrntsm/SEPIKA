use super::*;
use crate::adjacency::NodeAdjacency;
use crate::section_shape::SectionShape;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};

#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum GirderEnd {
    I,
    J,
    Axis(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum ProfileLength {
    Mm(f64),
    Ratio(f64),
}

impl ProfileLength {
    /// 比率は元の大梁の実材軸全長に対する値。
    pub fn mm(self, length_mm: f64) -> Result<f64, String> {
        let value = match self {
            Self::Mm(mm) => mm,
            Self::Ratio(r) if (0.0..=1.).contains(&r) => r * length_mm,
            Self::Ratio(_) => return Err("端部の長さの比率は0～1で指定してください".into()),
        };
        if value.is_finite() && value >= 0. {
            Ok(value)
        } else {
            Err("端部の長さは有限の非負値で指定してください".into())
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum ProfileAlignment {
    Top,
    Center,
    Bottom,
    OffsetMm(f64),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GirderEndProfile {
    pub story: StoryId,
    pub symbol: String,
    pub end: GirderEnd,
    /// 未指定時はその端の割当断面に従う。指定時は符号を変えず寸法を保持する。
    pub shape: Option<SectionShape>,
    /// 端部寸法を直接指定した場合の継手仕様。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub splice: Option<String>,
    pub from_face: bool,
    pub constant: ProfileLength,
    pub haunch: ProfileLength,
    pub alignment: ProfileAlignment,
}

/// 元材の各端から内側への距離 \[mm\]。rule は同じモデルの girder_profiles の添字。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResolvedGirderEnd {
    pub rule: usize,
    pub origin_mm: f64,
    pub constant_mm: f64,
    pub haunch_mm: f64,
}

impl ResolvedGirderEnd {
    pub fn extent_mm(self) -> f64 {
        self.origin_mm + self.constant_mm + self.haunch_mm
    }
}

impl Model {
    /// 通り側の指定は i・j の指定に優先する。通りに沿う梁には通り側の指定を適用しない。
    pub fn resolve_girder_profiles(
        &self,
    ) -> Result<BTreeMap<ElemId, [Option<ResolvedGirderEnd>; 2]>, String> {
        self.validate_girder_runs()?;
        let mut result = BTreeMap::new();
        if self.girder_profiles.is_empty() {
            return Ok(result);
        }
        let mut groups = HashMap::<_, Vec<_>>::new();
        let mut keys = std::collections::HashSet::new();
        for (index, rule) in self.girder_profiles.iter().enumerate() {
            if self
                .stories
                .get(rule.story.index())
                .is_none_or(|s| s.id != rule.story)
                || !self
                    .sections
                    .iter()
                    .any(|s| s.name == rule.symbol && s.frame_use == Some(FrameSectionUse::Girder))
            {
                return Err(format!(
                    "大梁 {} の端部条件が参照する階または符号がありません",
                    rule.symbol
                ));
            }
            if !keys.insert((rule.story, &rule.symbol, &rule.end)) {
                return Err("同じ階・符号・端部条件が重複しています".into());
            }
            let constant = rule.constant.mm(1.)?;
            let haunch = rule.haunch.mm(1.)?;
            if constant == 0. && haunch == 0. {
                return Err("端部断面長とハンチ長の少なくとも一方は正の値が必要です".into());
            }
            if matches!(rule.alignment,ProfileAlignment::OffsetMm(v) if !v.is_finite()) {
                return Err("偏心量が非有限です".into());
            }
            if let Some(shape) = &rule.shape {
                shape.input_section(SectionId(0), rule.symbol.clone())?;
            }
            let axis = if let GirderEnd::Axis(name) = &rule.end {
                let mut axes = self
                    .axes
                    .iter()
                    .flat_map(|g| g.axes.iter().map(move |a| (&g.kind, a)))
                    .filter(|(_, a)| a.name == *name);
                let err = || format!("端部条件の通り「{name}」を一意に特定できません");
                let (kind, a) = axes.next().ok_or_else(err)?;
                if axes.next().is_some() {
                    return Err(err());
                }
                Some((kind, a.distance.ok_or_else(err)?))
            } else {
                None
            };
            groups
                .entry((rule.story, rule.symbol.as_str()))
                .or_default()
                .push((index, axis));
        }
        let stories = self.node_stories();
        let mut adjacency = None;
        let mut central = HashMap::new();
        for elem in &self.elements {
            let Some(sec) = self
                .element_section(elem)
                .filter(|s| s.frame_use == Some(FrameSectionUse::Girder))
            else {
                continue;
            };
            let Some(story) = self.input_member_story(elem, &stories) else {
                if self
                    .girder_profiles
                    .iter()
                    .any(|rule| rule.symbol == sec.name)
                {
                    return Err(format!(
                        "大梁 {} #{} の所属階が不明で端部条件を判定できません",
                        sec.name, elem.id.0
                    ));
                }
                continue;
            };
            let Some(group) = groups.get(&(story, sec.name.as_str())) else {
                continue;
            };
            let label = format!(
                "{} {} #{}",
                self.stories[story.index()].name,
                sec.name,
                elem.id.0
            );
            if central
                .insert((story, sec.name.as_str()), sec.id)
                .is_some_and(|id| id != sec.id)
            {
                return Err(format!(
                    "{label} と同じ階・符号に異なる中央断面があります。割当を確認してください"
                ));
            }
            let [i, j] = elem.nodes.as_slice() else {
                return Err(format!("{label} の両端を確認できません"));
            };
            let run = self.girder_run(elem.id);
            let outer = run.map_or([true; 2], |r| r.outer_ends(elem.id));
            let mut selected = [None::<usize>; 2];
            for &(index, axis) in group {
                let side = if let Some((kind, d)) = axis {
                    let on = |id| -> Result<bool, String> {
                        let coord = self.node(id).ok_or("端部節点がありません")?.coord;
                        Ok((kind
                            .distance_of(coord[0], coord[1])
                            .ok_or("通り位置を確認できません")?
                            - d)
                            .abs()
                            <= 1.)
                    };
                    match (on(*i)?, on(*j)?) {
                        (true, false) => 0,
                        (false, true) => 1,
                        _ => continue,
                    }
                } else {
                    usize::from(self.girder_profiles[index].end == GirderEnd::J)
                };
                if !outer[side] {
                    continue;
                }
                if let Some(old) = selected[side] {
                    if matches!(self.girder_profiles[old].end, GirderEnd::Axis(_)) {
                        if axis.is_some() {
                            return Err(format!("{label} の同じ端で通り指定が競合します"));
                        }
                        continue;
                    }
                }
                selected[side] = Some(index);
            }
            if selected == [None; 2] {
                continue;
            }
            let length_mm = run.map_or_else(|| self.member_length(elem), |r| r.length_mm(self));
            let mut ends = [None; 2];
            for (side, choice) in selected.into_iter().enumerate() {
                let Some(index) = choice else { continue };
                let rule = &self.girder_profiles[index];
                if rule.shape.as_ref().is_some_and(|shape| {
                    sec.shape.as_ref().is_none_or(|central| {
                        std::mem::discriminant(central) != std::mem::discriminant(shape)
                    })
                }) {
                    return Err(format!(
                        "{label} の端部寸法は中央と同じ断面種別で指定してください"
                    ));
                }
                let origin_mm = if rule.from_face {
                    let faces = crate::face_distance::girder_column_faces(
                        self,
                        elem,
                        adjacency.get_or_insert_with(|| NodeAdjacency::primary_frame(self)),
                    )
                    .ok_or_else(|| format!("{label} の実柱面を確認できません"))?;
                    let face = faces[side].as_ref().map_err(|message| {
                        format!(
                            "{label} の{}端　{message}",
                            if side == 0 { "i" } else { "j" }
                        )
                    })?;
                    if side == 0 {
                        face.position_mm
                    } else {
                        face.length_mm - face.position_mm
                    }
                } else {
                    0.
                };
                ends[side] = Some(ResolvedGirderEnd {
                    rule: index,
                    origin_mm,
                    constant_mm: rule.constant.mm(length_mm)?,
                    haunch_mm: rule.haunch.mm(length_mm)?,
                });
            }
            let used_mm = ends.iter().flatten().map(|e| e.extent_mm()).sum::<f64>();
            if !length_mm.is_finite() || !used_mm.is_finite() || used_mm >= length_mm {
                return Err(format!("{label} の端部断面とハンチが重なり、中央区間を確保できません（全長 {length_mm:.1} mm）"));
            }
            result.insert(elem.id, ends);
        }
        for run in &self.girder_runs {
            let span = self.girder_profile_span(run.members[0], &result);
            if span
                .ends
                .iter()
                .flatten()
                .map(|e| e.extent_mm())
                .sum::<f64>()
                >= span.length_mm
            {
                return Err(format!(
                    "一本材 #{} の両端の端部断面とハンチが重なり、中央区間を確保できません",
                    run.members[0].0
                ));
            }
        }
        Ok(result)
    }

    /// 線形解析用の作業モデルに端部断面を展開する。中央断面、部材 ID、元材長を維持する。
    /// エラー時は作業モデルを破棄すること。
    pub fn prepare_girder_profiles(
        &mut self,
    ) -> Result<BTreeMap<ElemId, [Option<ResolvedGirderEnd>; 2]>, String> {
        let profiles = self.resolve_girder_profiles()?;
        let mut generated = HashMap::new();
        for (&id, ends) in &profiles {
            let elem = &self.elements[id.index()];
            let center_id = elem.section.ok_or("大梁の中央断面が未指定です")?;
            let mut ids = self.member_end_sections(id);
            for (side, end) in ends.iter().enumerate() {
                let Some(end) = end else { continue };
                let center = &self.sections[center_id.index()];
                let assigned = ids[side].unwrap_or(center_id);
                let source = self.section(assigned).ok_or("大梁の端部断面がありません")?;
                let rule = &self.girder_profiles[end.rule];
                let label = format!(
                    "大梁 {} #{} {}端",
                    rule.symbol,
                    id.0,
                    if side == 0 { "i" } else { "j" }
                );
                if let Some(shape) = &rule.shape {
                    if source.shape.as_ref() != Some(shape) || source.material != center.material {
                        let key = (center_id, end.rule);
                        let section = if let Some(&saved) = generated.get(&key) {
                            saved
                        } else {
                            let next = SectionId(self.sections.len() as u32);
                            let mut name = format!("{}（端部{}）", center.name, next.0);
                            while self.sections.iter().any(|s| s.name == name) {
                                name.push('′');
                            }
                            let mut sec = shape.input_section(next, name)?;
                            sec.frame_use = center.frame_use;
                            sec.material = center.material;
                            sec.rebar_material = center.rebar_material;
                            sec.shear_rebar_material = center.shear_rebar_material;
                            self.sections.push(sec);
                            generated.insert(key, next);
                            next
                        };
                        ids[side] = Some(section);
                    }
                }
                let center = &self.sections[center_id.index()];
                let section = self
                    .section(ids[side].unwrap_or(center_id))
                    .ok_or("端部断面がありません")?;
                section
                    .ensure_properties_resolved()
                    .map_err(|e| format!("{label}　{e}"))?;
                if end.haunch_mm > 0. && !linear_weight_transition(center, section) {
                    return Err(format!("{label} のハンチは同一材料で板厚とフィレット半径・角Rが共通のH形鋼または角形鋼管に限ります。断面積を直線補間できません"));
                }
            }
            self.validate_member_end_sections(id, ids)
                .map_err(|e| e.to_string())?;
            self.set_member_end_sections(id, ids);
        }
        Ok(profiles)
    }

    pub(super) fn check_girder_profiles_for_analysis(&self) -> Result<(), String> {
        let active = self.resolve_girder_profiles()?;
        if let Some((id, ends)) = active.first_key_value() {
            let rule = &self.girder_profiles[ends.iter().flatten().next().unwrap().rule];
            return Err(format!("{} {} #{} など{}本に変断面の指定があります。新UIの区間対応の線形応力解析・断面算定を使用してください",self.stories[rule.story.index()].name,rule.symbol,id.0,active.len()));
        }
        Ok(())
    }
}

fn linear_weight_transition(center: &Section, end: &Section) -> bool {
    if center.id == end.id {
        return true;
    }
    if center.material != end.material {
        return false;
    }
    match (&center.shape, &end.shape) {
        (
            Some(SectionShape::SteelH {
                web_thick: a,
                flange_thick: b,
                root_r: c,
                ..
            }),
            Some(SectionShape::SteelH {
                web_thick: x,
                flange_thick: y,
                root_r: z,
                ..
            }),
        ) => (a, b, c) == (x, y, z),
        (
            Some(SectionShape::SteelBox {
                thick: a,
                horizontal_thick: b,
                corner_r: c,
                ..
            }),
            Some(SectionShape::SteelBox {
                thick: x,
                horizontal_thick: y,
                corner_r: z,
                ..
            }),
        ) => (a, b, c) == (x, y, z),
        (
            Some(SectionShape::RcBeamRect { b, d, .. }),
            Some(SectionShape::RcBeamRect { b: x, d: y, .. }),
        ) => (b, d) == (x, y),
        _ => false,
    }
}
