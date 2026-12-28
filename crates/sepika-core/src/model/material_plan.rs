use super::*;
use crate::section_shape::{RebarSize, SectionShape};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SectionMaterialRole {
    Main,
    Rebar,
    ShearRebar,
}
impl SectionMaterialRole {
    pub const ALL: [Self; 3] = [Self::Main, Self::Rebar, Self::ShearRebar];
    pub fn label(self) -> &'static str {
        match self {
            Self::Main => "主材料",
            Self::Rebar => "主筋・縦筋",
            Self::ShearRebar => "せん断補強筋・横筋",
        }
    }
    pub fn slot(self, sec: &mut Section) -> &mut Option<MaterialId> {
        match self {
            Self::Main => &mut sec.material,
            Self::Rebar => &mut sec.rebar_material,
            Self::ShearRebar => &mut sec.shear_rebar_material,
        }
    }
    pub fn assigned(self, sec: &Section) -> Option<MaterialId> {
        match self {
            Self::Main => sec.material,
            Self::Rebar => sec.rebar_material,
            Self::ShearRebar => sec.shear_rebar_material,
        }
    }
    pub fn size(self, sec: &Section) -> Option<RebarSize> {
        let shape = sec.shape.as_ref()?;
        let (main, shear) = match shape {
            SectionShape::RcWall { bars, .. } => (
                RebarSize::Standard(bars.vertical.dia),
                RebarSize::Standard(bars.horizontal.dia),
            ),
            _ => shape.rebar_sizes()?,
        };
        match self {
            Self::Main => None,
            Self::Rebar => Some(main),
            Self::ShearRebar => Some(shear),
        }
    }
    pub fn accepts(self, sec: &Section, category: MaterialCategory) -> bool {
        match self {
            Self::Main => {
                category != MaterialCategory::Rebar
                    && sec
                        .shape
                        .as_ref()
                        .is_none_or(|s| s.is_steel() == (category == MaterialCategory::Steel))
            }
            _ => category == MaterialCategory::Rebar && self.size(sec).is_some(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MaterialScope {
    pub role: SectionMaterialRole,
    pub category: MaterialCategory,
    /// 断面の階名に一致するものだけを対象とする。None は階指定なしを含む。
    pub floor: Option<String>,
    pub usage: Option<FrameSectionUse>,
    pub size: Option<RebarSize>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MaterialRule {
    pub scope: MaterialScope,
    pub material: MaterialId,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct MaterialLink {
    pub section: SectionId,
    pub role: SectionMaterialRole,
    pub category: MaterialCategory,
}

/// 標準参照のない欄は断面の材料 ID が個別指定、None が未設定。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MaterialPlan {
    pub rules: Vec<MaterialRule>,
    pub links: Vec<MaterialLink>,
}

impl MaterialPlan {
    pub fn is_empty(&self) -> bool {
        self.rules.is_empty() && self.links.is_empty()
    }
    pub fn link(&self, id: SectionId, role: SectionMaterialRole) -> Option<MaterialLink> {
        self.links
            .iter()
            .find(|l| l.section == id && l.role == role)
            .copied()
    }
    pub fn copy_links(&mut self, from: SectionId, to: SectionId) {
        for role in SectionMaterialRole::ALL {
            if let Some(link) = self.link(from, role) {
                self.links.push(MaterialLink {
                    section: to,
                    ..link
                });
            }
        }
    }
    /// 条件数が最多の標準を採用する。同順位で異なる採用値がある場合と該当なしはエラー。
    pub fn resolve(&self, sec: &Section, link: MaterialLink) -> Result<MaterialId, String> {
        let context = || format!("{} の{}", sec.display_name(), link.role.label());
        if !link.role.accepts(sec, link.category) {
            return Err(format!(
                "{}に{}の標準は指定できません",
                context(),
                link.category.label()
            ));
        }
        let mut best = None;
        let mut conflict = false;
        for rule in &self.rules {
            let s = &rule.scope;
            if s.category != link.category
                || s.role != link.role
                || s.floor.is_some() && s.floor != sec.floor
                || s.usage.is_some() && s.usage != sec.frame_use
                || s.size.is_some() && s.size != link.role.size(sec)
            {
                continue;
            }
            let rank = s.floor.is_some() as u8 + s.usage.is_some() as u8 + s.size.is_some() as u8;
            match best {
                Some((n, id)) if rank == n => conflict |= id != rule.material,
                Some((n, _)) if rank < n => (),
                _ => {
                    best = Some((rank, rule.material));
                    conflict = false;
                }
            }
        }
        if conflict {
            return Err(format!(
                "{}の標準が競合しています。条件を組み合わせた標準を指定してください",
                context()
            ));
        }
        best.map(|(_, id)| id)
            .ok_or_else(|| format!("{}に該当する標準がありません", context()))
    }
    pub fn refresh(&self, sec: &mut Section) -> Result<(), String> {
        let id = sec.id;
        for link in self.links.iter().filter(|l| l.section == id) {
            *link.role.slot(sec) = Some(self.resolve(sec, *link)?);
        }
        Ok(())
    }
    pub fn validate_refs(&self, m: &Model) -> Result<(), String> {
        for (i, r) in self.rules.iter().enumerate() {
            let s = &r.scope;
            if self.rules[..i].iter().any(|x| x.scope == *s)
                || !m
                    .materials
                    .get(r.material.index())
                    .is_some_and(|v| v.id == r.material && v.category == s.category)
                || (s.role == SectionMaterialRole::Main) == (s.category == MaterialCategory::Rebar)
                || s.size.is_some() && s.category != MaterialCategory::Rebar
                || matches!(s.size, Some(RebarSize::DiameterMm(d)) if !d.is_finite() || d <= 0.)
                || s.floor.as_ref().is_some_and(|f| f.trim().is_empty())
            {
                return Err(format!(
                    "材料標準 {} の重複・区分・参照先を確認してください",
                    i + 1
                ));
            }
        }
        let mut slots = std::collections::HashSet::new();
        for (i, l) in self.links.iter().enumerate() {
            if !slots.insert((l.section, l.role))
                || m.sections
                    .get(l.section.index())
                    .is_none_or(|sec| sec.id != l.section)
            {
                return Err(format!("材料標準の参照 {} が重複または不正です", i + 1));
            }
        }
        Ok(())
    }
    pub fn validate(&self, m: &Model) -> Result<(), String> {
        self.validate_refs(m)?;
        for &l in &self.links {
            let sec = &m.sections[l.section.index()];
            if l.role.assigned(sec) != Some(self.resolve(sec, l)?) {
                return Err(format!(
                    "{} の{}が標準と一致しません",
                    sec.display_name(),
                    l.role.label()
                ));
            }
        }
        Ok(())
    }
}
