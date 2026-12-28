use super::*;
use crate::section_shape::SectionShape;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ColumnBaseKind {
    Exposed,
    Wrapped,
    Embedded,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnchorBolts {
    pub count: u32,
    pub diameter_mm: f64,
    pub grade: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BaseSpringSource {
    Direct,
    Manufacturer,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BaseSprings {
    pub source: BaseSpringSource,
    /// 柱の局所 y・z 軸まわりの回転剛性 [N·mm/rad]。
    pub bending_nmm_rad: [f64; 2],
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ColumnBaseSpec {
    pub mark: String,
    pub kind: ColumnBaseKind,
    /// 既製品のメーカー・型式。一般柱脚では None。
    pub product: Option<String>,
    /// 幅・奥行き・板厚 (mm)。
    pub plate_mm: Option<[f64; 3]>,
    pub anchors: Option<AnchorBolts>,
    /// 根巻き高さまたは埋込み深さ (mm)。解析位置は決めない。
    pub detail_mm: Option<f64>,
    pub springs: Option<BaseSprings>,
}
impl ColumnBaseSpec {
    pub fn validate(&self) -> Result<(), String> {
        if self.mark.is_empty() || self.mark.chars().any(char::is_whitespace) {
            return Err("柱脚符号は空白を含めずに入力してください".into());
        }
        let positive = |x: f64| x.is_finite() && x > 0.;
        if self.product.as_ref().is_some_and(|v| v.trim().is_empty()) {
            return Err("既製品のメーカー・型式を入力してください".into());
        }
        if self.plate_mm.is_some_and(|p| !p.into_iter().all(positive)) {
            return Err("ベースプレートの幅・奥行き・板厚には正の有限値が必要です".into());
        }
        if self
            .anchors
            .as_ref()
            .is_some_and(|a| a.count == 0 || !positive(a.diameter_mm) || a.grade.trim().is_empty())
        {
            return Err("アンカーボルトの本数・径・材種を確認してください".into());
        }
        if let Some(k) = self.springs {
            if self.kind != ColumnBaseKind::Exposed {
                return Err("露出柱脚以外に回転ばねを登録できません".into());
            }
            if k.source == BaseSpringSource::Manufacturer && self.product.is_none() {
                return Err("メーカー指定値にはメーカー・型式を入力してください".into());
            }
            if !k.bending_nmm_rad.into_iter().all(positive) {
                return Err("柱脚回転剛性は正の有限値で指定してください".into());
            }
        }
        if self
            .detail_mm
            .is_some_and(|x| !positive(x) || self.kind == ColumnBaseKind::Exposed)
        {
            return Err("根巻き高さ・埋込み深さには正の有限値が必要です".into());
        }
        Ok(())
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SectionBase {
    pub section: SectionId,
    pub mark: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MemberBase {
    pub elem: ElemId,
    /// None はこの柱だけ標準柱脚を使用しない指定。
    pub mark: Option<String>,
    /// 個別指定で登録値を使う場合に true。
    pub apply_springs: bool,
}

impl Model {
    /// 鉄骨柱の下端を i = 0、j = 1 で返す。水平材・二次部材の間柱は対象外。
    pub fn column_foot(&self, e: &ElementData) -> Option<(usize, SectionId)> {
        if e.kind != ElementKind::Beam
            || self.element_section(e)?.frame_use != Some(FrameSectionUse::Column)
        {
            return None;
        }
        let [i, j] = e.nodes.as_slice() else {
            return None;
        };
        let dz_mm = self.node(*j)?.coord[2] - self.node(*i)?.coord[2];
        if !dz_mm.is_finite() || dz_mm.abs() <= DIAPHRAGM_LEVEL_TOL_MM {
            return None;
        }
        let side = usize::from(dz_mm < 0.);
        let section = self.member_section_at_node(e, e.nodes[side])?;
        (section.frame_use == Some(FrameSectionUse::Column) && section.shape.as_ref()?.is_steel())
            .then_some((side, section.id))
    }
    pub fn standard_base(&self, id: SectionId) -> Option<&str> {
        self.section_bases
            .iter()
            .find(|b| b.section == id)
            .map(|b| b.mark.as_str())
    }
    fn steel_below(&self, node: NodeId) -> bool {
        self.elements.iter().any(|other| {
            if other.kind != ElementKind::Beam || !other.nodes.contains(&node) {
                return false;
            }
            let [i, j] = other.nodes.as_slice() else {
                return false;
            };
            let opposite = if *i == node { *j } else { *i };
            self.node(opposite)
                .zip(self.node(node))
                .is_some_and(|(lower, upper)| {
                    lower.coord[2] + DIAPHRAGM_LEVEL_TOL_MM < upper.coord[2]
                })
                && self
                    .element_section(other)
                    .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column))
                && self
                    .member_section_at_node(other, node)
                    .and_then(|s| s.shape.as_ref())
                    .is_some_and(SectionShape::is_steel)
        })
    }
    /// 個別指定（省略を含む）を優先。標準は直下に鉄骨柱がない柱下端に適用する。
    pub fn column_base(&self, e: &ElementData) -> Option<&ColumnBaseSpec> {
        if self.column_bases.is_empty() {
            return None;
        }
        let mark = if let Some(b) = self.member_bases.iter().find(|b| b.elem == e.id) {
            b.mark.as_deref()?
        } else {
            let (side, section) = self.column_foot(e)?;
            let mark = self.standard_base(section)?;
            if self.steel_below(e.nodes[side]) {
                return None;
            }
            mark
        };
        self.column_bases.iter().find(|s| s.mark == mark)
    }
    pub fn column_base_springs(&self, e: &ElementData) -> Option<(usize, BaseSprings)> {
        if self
            .member_bases
            .iter()
            .any(|r| r.elem == e.id && !r.apply_springs)
        {
            return None;
        }
        let k = self.column_base(e)?.springs?;
        Some((self.column_foot(e)?.0, k))
    }
    pub fn has_column_base_springs(&self) -> bool {
        self.column_bases.iter().any(|s| s.springs.is_some())
            && self
                .elements
                .iter()
                .any(|e| self.column_base_springs(e).is_some())
    }
    pub fn validate_column_bases(&self) -> Result<(), String> {
        let mut names = HashSet::new();
        for spec in &self.column_bases {
            spec.validate()?;
            if !names.insert(spec.mark.as_str()) {
                return Err(format!("柱脚符号 {} が重複しています", spec.mark));
            }
        }
        let mut sections = HashSet::new();
        for b in &self.section_bases {
            if !sections.insert(b.section)
                || !names.contains(b.mark.as_str())
                || !self.section(b.section).is_some_and(|s| {
                    s.frame_use == Some(FrameSectionUse::Column)
                        && s.shape.as_ref().is_some_and(SectionShape::is_steel)
                })
            {
                return Err(format!("断面 #{} の標準柱脚を確認してください。鉄骨柱断面と登録済みの柱脚符号が必要です",b.section.0));
            }
        }
        let mut assigned = HashSet::new();
        for b in &self.member_bases {
            if b.apply_springs {
                let e = self.element(b.elem).ok_or("柱脚ばねの割当先がありません")?;
                self.column_base_springs(e).ok_or_else(|| {
                    format!(
                        "部材 #{} に適用する露出柱脚の回転剛性がありません",
                        b.elem.0
                    )
                })?;
            }
            if !assigned.insert(b.elem)
                || b.mark.as_ref().is_some_and(|s| !names.contains(s.as_str()))
                || self
                    .element(b.elem)
                    .and_then(|e| self.column_foot(e))
                    .is_none()
            {
                return Err(format!("部材 #{} の個別柱脚を確認してください。鉄骨柱の下端と登録済みの柱脚符号が必要です",b.elem.0));
            }
        }
        if self.column_bases.iter().any(|s| s.springs.is_some()) {
            for e in &self.elements {
                if self.post_restraints(e.id).is_some() && self.column_base_springs(e).is_some() {
                    return Err(format!(
                        "部材 #{} の間柱の拘束と柱脚ばねを重ねることはできません",
                        e.id.0
                    ));
                }
            }
        }
        Ok(())
    }
}
