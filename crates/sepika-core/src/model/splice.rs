use super::*;
use crate::adjacency::NodeAdjacency;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashSet};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SectionSplice {
    pub section: SectionId,
    pub specification: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum SpliceOrigin {
    I,
    J,
    Center,
    FaceI,
    FaceJ,
}

/// 端部・柱フェースは材内向き、中央は j 端向きが正 \[mm\]。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SplicePosition {
    pub origin: SpliceOrigin,
    pub offset_mm: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MemberSplices {
    pub elem: ElemId,
    pub positions: Vec<SplicePosition>,
}

/// i 端・j 端・X形交差部の順。未指定箇所は断面の標準仕様を参照する。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BraceJoints {
    pub elem: ElemId,
    pub overrides: [Option<String>; 3],
}

impl Model {
    pub fn splice_specification(&self, id: SectionId) -> Option<&str> {
        self.section_splices
            .iter()
            .find(|s| s.section == id)
            .map(|s| s.specification.as_str())
    }

    pub fn validate_splice_refs(&self) -> Result<(), String> {
        let mut sections = HashSet::new();
        let valid = |s: &str| !s.trim().is_empty() && !s.chars().any(char::is_control);
        for s in &self.section_splices {
            if self.section(s.section).is_none()
                || !sections.insert(s.section)
                || !valid(&s.specification)
            {
                return Err(format!(
                    "断面 #{} の継手仕様が不正または重複しています",
                    s.section.0
                ));
            }
        }
        for r in &self.girder_profiles {
            if r.splice.as_ref().is_some_and(|s| {
                !valid(s) || r.shape.as_ref().is_none_or(|shape| !shape.is_steel())
            }) {
                return Err(format!("{} の端部の継手仕様を確認してください", r.symbol));
            }
        }
        let mut braces = HashSet::new();
        for row in &self.brace_joints {
            if self
                .element(row.elem)
                .is_none_or(|e| e.kind != ElementKind::Brace)
                || !braces.insert(row.elem)
                || row.overrides.iter().all(Option::is_none)
                || row.overrides.iter().flatten().any(|s| !valid(s))
            {
                return Err(format!(
                    "ブレース #{} の接合部が不正または重複しています",
                    row.elem.0
                ));
            }
        }
        let mut members = HashSet::new();
        for m in &self.member_splices {
            if self.element(m.elem).is_none()
                || !members.insert(m.elem)
                || m.positions.is_empty()
                || m.positions.iter().any(|v| !v.offset_mm.is_finite())
            {
                return Err(format!(
                    "部材 #{} の継手位置が不正または重複しています",
                    m.elem.0
                ));
            }
        }
        Ok(())
    }

    /// 指定順の i 端からの距離 \[mm\]。未解決の実柱面・材外・重複は部材ごとに返す。
    pub fn splice_distances_mm(
        &self,
        rows: &[MemberSplices],
    ) -> BTreeMap<ElemId, Result<Vec<f64>, String>> {
        let mut adjacency = None;
        rows.iter()
            .map(|row| {
                let mut resolve = || -> Result<Vec<f64>, String> {
                    let e = self.element(row.elem).ok_or("部材がありません")?;
                    let sec = self.element_section(e).ok_or("断面がありません")?;
                    if e.kind != ElementKind::Beam
                        || e.nodes.len() != 2
                        || !matches!(
                            sec.frame_use,
                            Some(FrameSectionUse::Column | FrameSectionUse::Girder)
                        )
                        || !sec.shape.as_ref().is_some_and(|s| s.is_steel())
                    {
                        return Err("鉄骨の柱または大梁を選択してください".into());
                    }
                    let len_mm = self.member_length(e);
                    if !len_mm.is_finite() || len_mm <= 0. {
                        return Err("材長を確認できません".into());
                    }
                    let mut faces = None;
                    let mut values = Vec::new();
                    for p in &row.positions {
                        use SpliceOrigin::*;
                        let d = p.offset_mm;
                        if !d.is_finite() || (p.origin != Center && d < 0.) {
                            return Err("材端・柱フェースからの距離は0以上です".into());
                        }
                        let x = match p.origin {
                            I => d,
                            J => len_mm - d,
                            Center => len_mm * 0.5 + d,
                            FaceI | FaceJ => {
                                if !self.is_girder(e.id) {
                                    return Err("柱フェースは大梁で指定してください".into());
                                }
                                let pair = faces
                                    .get_or_insert_with(|| {
                                        crate::face_distance::girder_column_faces(
                                            self,
                                            e,
                                            adjacency.get_or_insert_with(|| {
                                                NodeAdjacency::primary_frame(self)
                                            }),
                                        )
                                    })
                                    .as_ref()
                                    .ok_or("実柱面を確認できません")?;
                                let j = p.origin == FaceJ;
                                let face = pair[usize::from(j)].as_ref().map_err(Clone::clone)?;
                                face.position_mm + if j { -d } else { d }
                            }
                        };
                        if !(0.0..=len_mm).contains(&x) {
                            return Err(format!(
                                "継手位置 {x:.2} mm は材長 {len_mm:.2} mm の範囲外です"
                            ));
                        }
                        if values.iter().any(|v: &f64| (x - v).abs() < 1e-6) {
                            return Err(format!("継手位置 {x:.2} mm が重複しています"));
                        }
                        values.push(x);
                    }
                    Ok(values)
                };
                (row.elem, resolve())
            })
            .collect()
    }
}
