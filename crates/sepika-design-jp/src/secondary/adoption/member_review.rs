//! 自動照査で決まらない個別条件。解析結果の不適合は登録対象に含めない。
use sepika_core::ids::ElemId;
use sepika_solver::nonlinear::pushover::{
    story_response::{EvaluationPoint, EvaluationPurpose},
    PushoverSign,
};
use sepika_solver::statics::analysis::SeismicDir;

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ReviewKind {
    WallFailurePrevention,
    SideColumnInteraction,
    TensionShear,
    LocalCollapseOnRemoval,
    BeamResistance,
}

#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ReviewTarget {
    pub direction: SeismicDir,
    pub sign: PushoverSign,
    pub purpose: EvaluationPurpose,
    pub run_id: String,
    pub step: u32,
    pub member: ElemId,
    pub kind: ReviewKind,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MemberReview {
    pub target: ReviewTarget,
    pub requirement: String,
    pub satisfied: Option<bool>,
    pub basis: String,
}

impl MemberReview {
    pub(in crate::secondary) fn required(
        point: &EvaluationPoint,
        sign: PushoverSign,
        member: ElemId,
        kind: ReviewKind,
        requirement: String,
    ) -> Self {
        Self {
            target: ReviewTarget {
                direction: point.direction,
                sign,
                purpose: point.purpose,
                run_id: point.run_id.clone(),
                step: point.step,
                member,
                kind,
            },
            requirement,
            satisfied: None,
            basis: String::new(),
        }
    }

    pub(crate) fn removal_causes_collapse(&self) -> bool {
        self.target.kind == ReviewKind::LocalCollapseOnRemoval
            && self.satisfied == Some(false)
            && !self.basis.trim().is_empty()
    }

    pub fn hold(&self) -> Option<String> {
        match self.satisfied {
            Some(true) if !self.basis.trim().is_empty() => None,
            Some(false) => Some(format!("個別確認NG　{}　{}", self.requirement, self.basis)),
            _ => Some(self.requirement.clone()),
        }
    }

    pub fn resolve(&mut self, records: &[Self]) {
        self.satisfied = None;
        self.basis.clear();
        let mut found = records
            .iter()
            .filter(|r| r.target == self.target && r.requirement == self.requirement);
        if let Some(record) = found.next().filter(|_| found.next().is_none()) {
            self.satisfied = record.satisfied;
            self.basis.clone_from(&record.basis);
        }
    }

    pub fn validate(&self, current: &[Self]) -> Result<(), String> {
        if self.satisfied.is_some() && self.basis.trim().is_empty() {
            return Err("個別確認には照査結果の根拠が必要です".into());
        }
        if !current
            .iter()
            .any(|r| r.target == self.target && r.requirement == self.requirement)
        {
            return Err(format!(
                "部材 ID {} の評価点または確認条件が現在の照査対象と一致しません",
                self.target.member.0
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 根拠の欠落と重複と異なる評価点では保留が残る() {
        let item = MemberReview {
            target: ReviewTarget {
                direction: SeismicDir::X,
                sign: PushoverSign::Positive,
                purpose: EvaluationPurpose::Ds,
                run_id: "a".into(),
                step: 1,
                member: ElemId(2),
                kind: ReviewKind::SideColumnInteraction,
            },
            requirement: "面外作用".into(),
            satisfied: None,
            basis: String::new(),
        };
        let mut proof = item.clone();
        proof.satisfied = Some(true);
        assert!(proof.hold().is_some());
        assert!(proof.validate(std::slice::from_ref(&item)).is_err());
        proof.basis = "試験用の根拠".into();
        let mut checked = item.clone();
        checked.resolve(std::slice::from_ref(&proof));
        assert!(checked.hold().is_none());
        let mut duplicate = item.clone();
        duplicate.resolve(&[proof.clone(), proof.clone()]);
        assert!(duplicate.hold().is_some());
        proof.satisfied = Some(false);
        checked.resolve(std::slice::from_ref(&proof));
        assert!(checked.hold().unwrap().contains("NG"));
        assert!(!proof.removal_causes_collapse());
        proof.target.kind = ReviewKind::LocalCollapseOnRemoval;
        assert!(proof.removal_causes_collapse());
        proof.target.kind = ReviewKind::SideColumnInteraction;
        proof.target.purpose = EvaluationPurpose::HoldingCapacity;
        assert!(proof.validate(&[item]).is_err());
    }
}
