use super::{BeamElement, ElementData, Model};
use sepika_element::frame::beam::{BeamStiffnessBasis, WallGirderMomentAxis};

/// 元材・区間で採用した断面性能。局所 Iz, Iy \[mm⁴\]、Asy, Asz, A \[mm²\]、J \[mm⁴\] の順。
#[derive(Debug, Clone, Copy)]
pub struct StiffnessSteps {
    pub basis: BeamStiffnessBasis,
    pub original_member: [f64; 6],
    /// 分割壁の取付区間に追加した EI, GA 倍率。局所 y, z 変位順。
    pub strips: [Option<[f64; 2]>; 2],
    pub before_individual: [f64; 6],
    pub individual: [f64; 6],
}

impl StiffnessSteps {
    /// 耐震壁の一体断面で置換した曲げ成分。EIz は 0、EIy は 1。
    pub fn composite_index(&self) -> Option<usize> {
        self.basis.factors.wall_composite.map(|b| match b.axis {
            WallGirderMomentAxis::SectionY => 0,
            WallGirderMomentAxis::SectionZ => 1,
        })
    }
}

#[derive(Clone)]
pub(in crate::statics::linear) struct ParentBeam {
    pub(in crate::statics::linear) beam: BeamElement,
    pub(super) steps: StiffnessSteps,
}

impl ParentBeam {
    pub(super) fn new(data: &ElementData, model: &Model) -> Result<Self, String> {
        let (beam, basis) = BeamElement::try_new_with_basis(data, model)?;
        let original_member = beam.section_properties();
        let steps = StiffnessSteps {
            basis,
            original_member,
            strips: [None; 2],
            before_individual: original_member,
            individual: [1.; 6],
        };
        Ok(Self { beam, steps })
    }

    pub(super) fn apply_individual(&mut self, factors: [f64; 6]) {
        let [iz, iy, ay, az, axial, torsion] = factors;
        self.steps.individual = factors;
        self.beam.iz *= iz;
        self.beam.iy *= iy;
        self.beam.as_y *= ay;
        self.beam.as_z *= az;
        self.beam.a *= axial;
        self.beam.j *= torsion;
    }
}

/// 長期の軸力無効化は該当ケースだけに適用する。通常・長期とも軸剛性 EA は N。
#[derive(Debug)]
pub struct PreparedAxial {
    pub young_n_mm2: f64,
    pub area_mm2: f64,
    pub ea_n: f64,
    pub long_factor: f64,
    pub long_ea_n: f64,
}

impl PreparedAxial {
    pub(super) fn new(model: &Model, data: &ElementData, young_n_mm2: f64, area_mm2: f64) -> Self {
        let long_factor = super::super::long_axial_factor(model, data, true);
        Self {
            young_n_mm2,
            area_mm2,
            ea_n: young_n_mm2 * area_mm2,
            long_factor,
            long_ea_n: young_n_mm2 * (area_mm2 * long_factor),
        }
    }
}
