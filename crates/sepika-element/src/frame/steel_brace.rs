//! 鋼ブレースの増分解析用軸ばね。力と伸びは引張正。
use super::truss::TrussElement;
use crate::behavior::{
    downcast_snapshot, validate_trial_increment, CheckpointError, Ctx, ElementBehavior,
    ElementUpdateError, LocalMat, LocalVec, MassOption,
};
use crate::factory::StrengthBasis;
use sepika_core::dof::DofMap;
use sepika_core::model::{AnalysisKind, ElementData, MaterialCategory, Model};
use smallvec::SmallVec;

#[derive(Clone, Copy, Default, serde::Serialize, serde::Deserialize)]
struct State {
    extension_mm: f64,
    force_n: f64,
    at_limit: bool,
}

pub(crate) struct SteelBrace {
    truss: TrussElement,
    tension_n: f64,
    compression_n: f64,
    committed: State,
    trial: State,
}

fn compression_ratio(lambda_b: f64) -> f64 {
    if lambda_b <= 0.15 {
        1.
    } else if lambda_b <= 0.3 {
        1. / (11. * lambda_b - 0.65)
    } else {
        1. / (6. * lambda_b + 0.85)
    }
}

/// 増分解析の実材軸（i→j）と軸力の限界値の正の大きさ \[N\]。
pub struct BraceLimits {
    pub axis: [f64; 3],
    pub tension_n: f64,
    pub compression_n: f64,
}

/// 材料強度で組み立てた通常の鋼ブレースのみを対象とする。
pub fn incremental_brace_limits(elem: &ElementData, model: &Model) -> Result<BraceLimits, String> {
    if elem.kind != sepika_core::model::ElementKind::Brace {
        return Err("通常の筋かい以外の軸耐力は未対応です".into());
    }
    let b = SteelBrace::try_new(
        elem,
        model,
        StrengthBasis::MaterialStrength,
        AnalysisKind::Incremental,
    )?
    .ok_or("鋼以外の筋かいです")?;
    Ok(BraceLimits {
        axis: b.truss.axis.rot[0],
        tension_n: b.tension_n,
        compression_n: b.compression_n,
    })
}

impl SteelBrace {
    pub(crate) fn applies(elem: &ElementData, model: &Model, kind: AnalysisKind) -> bool {
        kind == AnalysisKind::Incremental
            && model
                .element_material(elem)
                .is_some_and(|m| m.category == MaterialCategory::Steel)
    }
    pub(crate) fn try_new(
        elem: &ElementData,
        model: &Model,
        basis: StrengthBasis,
        kind: AnalysisKind,
    ) -> Result<Option<Self>, String> {
        if !Self::applies(elem, model, kind) {
            return Ok(None);
        }
        let fy = basis
            .steel_yield_mpa(elem, model)
            .map_err(|reason| format!("筋かい ID {} の鋼材強度: {reason}", elem.id.0))?;
        let truss = TrussElement::try_new(elem, model)?;
        let section = model.element_section(elem).ok_or("ブレース断面未指定")?;
        let error = |what: &str| format!("筋かい ID {} の軸ばね: {what}", elem.id.0);
        let fy = fy.ok_or_else(|| error("降伏応力度が未指定です"))?;
        if ![truss.a, truss.e, fy, section.iy, section.iz]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
        {
            return Err(error("A・E・Fy・Iy・Iz は正の有限値が必要です"));
        }
        use sepika_core::model::PropertyBasis;
        if [section.property_basis.iy, section.property_basis.iz]
            .contains(&PropertyBasis::PendingShape)
        {
            return Err(error("断面二次モーメントが未算定です"));
        }
        let radius_mm = (section.iy.min(section.iz) / truss.a).sqrt();
        // 実材軸端に回転抵抗を持たないトラス。通常検定用の曲げ座屈長さとは異なる。
        let lambda_b =
            (fy / truss.e).sqrt() * (0.75 * truss.length / radius_mm) / std::f64::consts::PI;
        let tension_n = fy * truss.a;
        let compression_n = tension_n * compression_ratio(lambda_b);
        if ![
            lambda_b,
            tension_n,
            compression_n,
            truss.e * truss.a / truss.length,
        ]
        .iter()
        .all(|x| x.is_finite() && *x > 0.)
        {
            return Err(error("細長比・軸剛性・軸耐力を算定できません"));
        }
        Ok(Some(Self {
            truss,
            tension_n,
            compression_n,
            committed: State::default(),
            trial: State::default(),
        }))
    }
}

impl ElementBehavior for SteelBrace {
    fn n_dof(&self) -> usize {
        12
    }
    fn global_dofs(&self, dof: &DofMap) -> SmallVec<[usize; 24]> {
        self.truss.global_dofs(dof)
    }
    fn mass_matrix(&self, opt: MassOption) -> LocalMat {
        self.truss.mass_matrix(opt)
    }
    fn tangent_stiffness(&self, ctx: &Ctx) -> LocalMat {
        if self.trial.at_limit {
            LocalMat::zeros(12)
        } else {
            self.truss.tangent_stiffness(ctx)
        }
    }
    fn internal_force(&self, _: &Ctx) -> LocalVec {
        let mut f = [0.; 12];
        f[0] = -self.trial.force_n;
        f[6] = self.trial.force_n;
        LocalVec {
            data: SmallVec::from_slice(&self.truss.axis.rotate_to_global(&f)),
        }
    }
    fn state_member_forces(&self, _: &Ctx) -> Option<super::beam::MemberForces> {
        let force = [self.trial.force_n, 0., 0., 0., 0., 0.];
        Some(super::beam::MemberForces {
            at: vec![(0., force), (1., force)],
        })
    }
    fn update_state(
        &mut self,
        du: &LocalVec,
        commit: bool,
        _: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        validate_trial_increment(du, 12)?;
        let d = self
            .truss
            .axis
            .rotate_to_local(du.data.as_slice().try_into().unwrap());
        let extension_mm = self.trial.extension_mm + (d[6] - d[0]);
        // Newton反復中の行き過ぎを塑性変形として残さない。
        let elastic_n = self.committed.force_n
            + self.truss.e * self.truss.a / self.truss.length
                * (extension_mm - self.committed.extension_mm);
        if !extension_mm.is_finite() || !elastic_n.is_finite() {
            return Err("鋼ブレースの伸びまたは軸力が非有限です".into());
        }
        self.trial = State {
            extension_mm,
            force_n: elastic_n.clamp(-self.compression_n, self.tension_n),
            at_limit: elastic_n >= self.tension_n || elastic_n <= -self.compression_n,
        };
        if commit {
            self.commit_state();
        }
        Ok(())
    }
    fn commit_state(&mut self) {
        self.committed = self.trial;
    }
    fn revert_state(&mut self) {
        self.trial = self.committed;
    }
    fn snapshot_state(&self) -> Box<dyn std::any::Any> {
        Box::new([self.committed, self.trial])
    }
    fn restore_state(&mut self, s: &dyn std::any::Any) {
        [self.committed, self.trial] = *downcast_snapshot::<[State; 2]>("SteelBrace", s);
    }
    fn serialize_checkpoint(&self) -> Vec<u8> {
        bincode::serialize(&[self.committed, self.trial]).expect("鋼ブレースの状態")
    }
    fn deserialize_checkpoint(&mut self, data: &[u8]) -> Result<(), CheckpointError> {
        [self.committed, self.trial] = bincode::deserialize::<[State; 2]>(data)
            .map_err(|e| CheckpointError::Decode(e.to_string()))?;
        Ok(())
    }
}

#[test]
fn compression_ratio_uses_the_three_slenderness_ranges() {
    for (lambda, expected) in [
        (0.1, 1.),
        (0.15, 1.),
        (0.2, 0.6451612903),
        (0.3, 0.3773584906),
        (0.5, 0.2597402597),
    ] {
        approx::assert_abs_diff_eq!(compression_ratio(lambda), expected, epsilon = 1e-9);
    }
}
