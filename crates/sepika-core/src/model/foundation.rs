use super::*;
use std::collections::{BTreeMap, HashSet};

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SupportSpec {
    pub restraint: Dof6Mask,
    /// 全体軸順。並進 N/mm、回転 N·mm/rad。
    pub spring: Option<[f64; 6]>,
}
impl SupportSpec {
    pub fn validate(self) -> Result<(), String> {
        let k = self.spring.unwrap_or_default();
        if self.restraint.0 > 63 || k.iter().any(|v| !v.is_finite() || *v < 0.) {
            return Err("拘束とばね剛性を確認してください。ばねは非負の有限値です".into());
        }
        if k.iter()
            .enumerate()
            .any(|(i, v)| self.restraint.0 & (1 << i) != 0 && *v != 0.)
        {
            return Err("固定方向のばねは 0 を指定してください".into());
        }
        if self.restraint == Dof6Mask::FREE && k == [0.; 6] {
            return Err("支点には少なくとも一方向の拘束またはばねが必要です".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FoundationKind {
    Support,
    Spread,
    Pile,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Foundation {
    pub center: NodeId,
    /// 柱芯支持では center と同じ。実支持位置への剛体接続では専用の支点節点。
    pub support: NodeId,
    pub mark: String,
    pub kind: FoundationKind,
    /// 柱芯から支持位置への全体 X・Y 偏心量 (mm)。
    pub offset_mm: [f64; 2],
}
impl Foundation {
    pub fn rigid(&self) -> bool {
        self.center != self.support
    }
    pub fn position_mm(&self, [x, y, z]: [f64; 3]) -> [f64; 3] {
        [x + self.offset_mm[0], y + self.offset_mm[1], z]
    }
    pub fn link(&self) -> Constraint {
        Constraint::RigidLink {
            master: self.support,
            slaves: vec![self.center],
            dofs: Dof6Mask::FIXED,
        }
    }
}
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Foundations {
    pub specs: BTreeMap<String, SupportSpec>,
    pub sites: Vec<Foundation>,
}
impl Foundations {
    pub fn is_empty(&self) -> bool {
        self.specs.is_empty() && self.sites.is_empty()
    }
    pub fn at(&self, node: NodeId) -> Option<&Foundation> {
        self.sites
            .iter()
            .find(|f| f.center == node || f.support == node)
    }
    pub fn rigid_center(&self, id: NodeId) -> bool {
        self.at(id).is_some_and(|f| f.center == id && f.rigid())
    }
    pub fn validate(&self, model: &Model) -> Result<(), String> {
        for (mark, spec) in &self.specs {
            if mark.is_empty() || mark.chars().any(char::is_whitespace) {
                return Err("支点符号は空白を含めずに指定してください".into());
            }
            spec.validate()?;
        }
        let mut used = HashSet::new();
        let mut dedicated = HashSet::new();
        let mut centers = HashSet::new();
        for f in &self.sites {
            let spec = self
                .specs
                .get(&f.mark)
                .ok_or_else(|| format!("支点条件 {} が未登録です", f.mark))?;
            let c = model.node(f.center).ok_or("基礎の柱芯節点がありません")?;
            let s = model.node(f.support).ok_or("基礎の支点節点がありません")?;
            if !used.insert(c.id) || (f.rigid() && !used.insert(s.id)) {
                return Err("基礎の節点が重複しています".into());
            }
            if s.restraint != spec.restraint || s.support_spring != spec.spring {
                return Err(format!(
                    "N{} の支点条件 {} を変更するには基礎・支点で再割当してください",
                    c.id.0, f.mark
                ));
            }
            let pos = f.position_mm(c.coord);
            if !pos.iter().all(|v| v.is_finite())
                || (f.kind == FoundationKind::Support && f.offset_mm != [0.; 2])
            {
                return Err("基礎の偏心量が不正です".into());
            }
            if !f.rigid() {
                continue;
            }
            if pos == c.coord
                || pos != s.coord
                || c.restraint != Dof6Mask::FREE
                || c.support_spring.is_some()
                || s.mass.is_some()
            {
                return Err("実支持位置・柱芯の拘束を確認してください。移動前には基礎の割当を解除してください".into());
            }
            dedicated.insert(s.id);
            centers.insert(c.id);
        }
        if dedicated.is_empty() {
            return Ok(());
        }
        let mut links = HashSet::new();
        for constraint in &model.constraints {
            let (master, other) = match constraint {
                Constraint::RigidLink { master, slaves, .. } if dedicated.contains(master) => {
                    let f = self.at(*master).unwrap();
                    if *constraint != f.link() || !links.insert(*master) {
                        return Err("実支持位置への剛体接続が不正です".into());
                    }
                    continue;
                }
                Constraint::RigidDiaphragm { master, slaves, .. } => {
                    let paired: HashSet<_> = slaves.iter().copied().collect();
                    (
                        *master,
                        self.sites.iter().any(|f| {
                            f.rigid() && paired.contains(&f.center) != paired.contains(&f.support)
                        }),
                    )
                }
                Constraint::RigidLink { master, slaves, .. } => (
                    *master,
                    slaves
                        .iter()
                        .any(|n| dedicated.contains(n) || centers.contains(n)),
                ),
                Constraint::Mpc { master, terms } => (
                    *master,
                    terms
                        .iter()
                        .any(|(n, _, _)| dedicated.contains(n) || centers.contains(n)),
                ),
            };
            if other || dedicated.contains(&master) || centers.contains(&master) {
                return Err("実支持位置への剛体接続と他の拘束を同じ節点には指定できません".into());
            }
        }
        if links != dedicated
            || model
                .elements
                .iter()
                .any(|e| e.nodes.iter().any(|n| dedicated.contains(n)))
            || model
                .load_cases
                .iter()
                .any(|case| case.nodal.iter().any(|l| dedicated.contains(&l.node)))
            || model
                .weight_settings
                .assignments
                .iter()
                .any(|a| matches!(a.scope,WeightScope::Node(n) if dedicated.contains(&n)))
        {
            return Err("実支持節点は剛体接続専用です。部材・荷重は柱芯に指定してください".into());
        }
        Ok(())
    }
}
impl Model {
    /// 支点条件・反力を参照する節点。実支持位置へ接続した柱芯のみ専用節点に読み替える。
    pub fn support_node(&self, id: NodeId) -> Option<&Node> {
        self.node(self.foundations.at(id).map_or(id, |f| f.support))
    }
    pub fn is_foundation_girder(&self, e: &ElementData) -> bool {
        if e.nodes.len() != 2
            || self.element_section(e).and_then(|s| s.frame_use) != Some(FrameSectionUse::Girder)
        {
            return false;
        }
        let base_mm = self.base_elevation();
        e.nodes.iter().all(|&id| {
            self.node(id).is_some_and(|n| {
                n.coord[2] <= base_mm + 1e-6
                    || (self
                        .support_node(id)
                        .is_some_and(|s| s.has_support(crate::dof::Dof::Uz))
                        && !self
                            .connected_column_other_nodes(id)
                            .any(|o| o.coord[2] < n.coord[2] - DIAPHRAGM_LEVEL_TOL_MM))
            })
        })
    }
}
