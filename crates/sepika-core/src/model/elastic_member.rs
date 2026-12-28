use super::*;

/// 元材の i・j 端の局所 x・y・z 回転と、弾性解析専用の剛性倍率。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ElasticMember {
    pub elem: ElemId,
    /// 未指定成分は既存の端条件とねじり自動判定を継承する。
    pub rotations: [[Option<EndCondition>; 3]; 2],
    /// EIz, EIy, GAy, GAz, EA, GJ の順。
    pub factors: [f64; 6],
}

impl ElasticMember {
    pub fn new(elem: ElemId) -> Self {
        Self {
            elem,
            rotations: [[None; 3]; 2],
            factors: [1.; 6],
        }
    }
}

impl Model {
    pub fn elastic_member(&self, elem: ElemId) -> ElasticMember {
        self.elastic_members
            .iter()
            .find(|a| a.elem == elem)
            .copied()
            .unwrap_or_else(|| ElasticMember::new(elem))
    }

    pub fn rotation_condition(&self, e: &ElementData, side: usize, axis: usize) -> EndCondition {
        self.elastic_member(e.id).rotations[side][axis].unwrap_or(e.end_cond[side])
    }

    pub fn validate_member_settings(&self) -> Result<(), String> {
        self.validate_elastic_members()?;
        self.validate_panel_overrides()
    }

    pub fn validate_elastic_members(&self) -> Result<(), String> {
        let mut seen = std::collections::HashSet::new();
        for a in &self.elastic_members {
            let id = a.elem.0;
            let e = self
                .element(a.elem)
                .filter(|e| e.kind == ElementKind::Beam && e.nodes.len() == 2)
                .ok_or_else(|| format!("部材 #{id} は柱・梁の個別条件を指定できません"))?;
            if !seen.insert(a.elem) || a.factors.iter().any(|k| !k.is_finite() || *k <= 0.) {
                return Err(format!(
                    "部材 #{id} の剛性倍率は正の有限値で、指定は1件にしてください"
                ));
            }
            if a.rotations.iter().flatten().flatten().any(|c| matches!(c,EndCondition::SemiRigid{k_theta} if !k_theta.is_finite() || *k_theta<=0.)) {
                return Err(format!("部材 #{id} の半剛接には正の有限な回転剛性が必要です"));
            }
            if self.post_restraints(a.elem).is_some() && a.rotations != [[None; 3]; 2] {
                return Err(format!(
                    "部材 #{id} は間柱の拘束条件と個別回転条件を併用できません"
                ));
            }
            if self
                .column_base_springs(e)
                .is_some_and(|(side, _)| a.rotations[side][1..].iter().any(Option::is_some))
            {
                return Err(format!("部材 #{id} の下端曲げは柱脚ばねと重複します"));
            }
        }
        Ok(())
    }
}
