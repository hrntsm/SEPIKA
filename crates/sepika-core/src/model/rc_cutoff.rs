use super::*;
use crate::error::CoreError;
use crate::section_shape::SectionShape;

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RcMemberCutoff {
    pub elem: ElemId,
    pub lengths_mm: RcCutoffLengths,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum RcCutoffLengths {
    /// 端部上端筋・端部下端筋・中央下端筋の順、各組は i 側・j 側の順。
    Girder([[Option<f64>; 2]; 3]),
    /// 柱の追加筋。i 端・j 端の順。
    Column([Option<f64>; 2]),
}

impl RcCutoffLengths {
    fn pairs(&self) -> &[[Option<f64>; 2]] {
        match self {
            Self::Girder(pairs) => pairs,
            Self::Column(pair) => std::slice::from_ref(pair),
        }
    }

    fn is_empty(&self) -> bool {
        self.pairs().iter().flatten().all(Option::is_none)
    }

    pub fn is_asymmetric(&self) -> bool {
        self.pairs().iter().any(|[i, j]| i != j)
    }

    pub fn reverse(&mut self) {
        match self {
            Self::Girder(pairs) => pairs.iter_mut().for_each(|pair| pair.reverse()),
            Self::Column(pair) => pair.reverse(),
        }
    }
}

impl Model {
    pub fn rc_member_cutoff(&self, id: ElemId) -> Option<RcCutoffLengths> {
        self.rc_member_cutoffs
            .iter()
            .find(|entry| entry.elem == id)
            .map(|entry| entry.lengths_mm)
    }

    pub fn set_rc_member_cutoff(&mut self, id: ElemId, lengths: Option<RcCutoffLengths>) {
        let Some(lengths_mm) = lengths.filter(|value| !value.is_empty()) else {
            self.rc_member_cutoffs.retain(|entry| entry.elem != id);
            return;
        };
        if let Some(entry) = self
            .rc_member_cutoffs
            .iter_mut()
            .find(|entry| entry.elem == id)
        {
            entry.lengths_mm = lengths_mm;
        } else {
            let index = self
                .rc_member_cutoffs
                .iter()
                .position(|entry| entry.elem > id)
                .unwrap_or(self.rc_member_cutoffs.len());
            self.rc_member_cutoffs.insert(
                index,
                RcMemberCutoff {
                    elem: id,
                    lengths_mm,
                },
            );
        }
    }

    /// 端部上・端部下は柱内法面から、中央下は内法中央からの実長 \[mm\]。各組は i 側・j 側の順。
    pub fn rc_girder_cutoff_lengths(&self, id: ElemId) -> [[Option<f64>; 2]; 3] {
        match self.rc_member_cutoff(id) {
            Some(RcCutoffLengths::Girder(values)) => values,
            _ => [[None; 2]; 3],
        }
    }

    pub fn set_rc_girder_cutoff_lengths(&mut self, id: ElemId, lengths_mm: [[Option<f64>; 2]; 3]) {
        self.set_rc_member_cutoff(id, Some(RcCutoffLengths::Girder(lengths_mm)));
    }

    /// 各端で柱中央に最も近い大梁面から中央向きに測った追加筋の実長 \[mm\]。i 端・j 端の順。
    pub fn rc_column_cutoff_lengths(&self, id: ElemId) -> [Option<f64>; 2] {
        match self.rc_member_cutoff(id) {
            Some(RcCutoffLengths::Column(values)) => values,
            _ => [None; 2],
        }
    }

    pub fn set_rc_column_cutoff_lengths(&mut self, id: ElemId, lengths_mm: [Option<f64>; 2]) {
        self.set_rc_member_cutoff(id, Some(RcCutoffLengths::Column(lengths_mm)));
    }

    pub fn validate_rc_column_cutoff_lengths(
        &self,
        id: ElemId,
        lengths_mm: [Option<f64>; 2],
    ) -> Result<(), CoreError> {
        self.validate_rc_cutoff(id, RcCutoffLengths::Column(lengths_mm))
    }

    pub fn validate_rc_girder_cutoff_lengths(
        &self,
        id: ElemId,
        lengths_mm: [[Option<f64>; 2]; 3],
    ) -> Result<(), CoreError> {
        self.validate_rc_cutoff(id, RcCutoffLengths::Girder(lengths_mm))
    }

    pub(super) fn validate_rc_cutoff(
        &self,
        id: ElemId,
        lengths_mm: RcCutoffLengths,
    ) -> Result<(), CoreError> {
        let elem = self
            .element(id)
            .ok_or_else(|| CoreError::DanglingRef(format!("RC打切り長さ -> 部材 {}", id.0)))?;
        Self::check_rc_cutoff(elem, self.element_section(elem), lengths_mm)
    }

    pub(super) fn check_rc_cutoff(
        elem: &ElementData,
        section: Option<&Section>,
        lengths_mm: RcCutoffLengths,
    ) -> Result<(), CoreError> {
        if lengths_mm.is_empty() {
            return Ok(());
        }
        let invalid = |reason: &str| {
            CoreError::InvalidInput(format!("ElemId({}) のRC打切り長さ: {reason}", elem.id.0))
        };
        if lengths_mm
            .pairs()
            .iter()
            .flatten()
            .flatten()
            .any(|value| !value.is_finite() || *value <= 0.)
        {
            return Err(invalid("実長は正の有限値 [mm] で指定してください"));
        }
        let compatible = section.is_some_and(|s| {
            matches!(
                (lengths_mm, s.frame_use, &s.shape),
                (
                    RcCutoffLengths::Girder(_),
                    Some(FrameSectionUse::Girder),
                    Some(SectionShape::RcBeamRect { .. })
                ) | (
                    RcCutoffLengths::Column(_),
                    Some(FrameSectionUse::Column),
                    Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
                )
            )
        });
        if elem.kind != ElementKind::Beam || !compatible {
            return Err(invalid("RC大梁・柱の用途と形状に合わせてください"));
        }
        Ok(())
    }
}
