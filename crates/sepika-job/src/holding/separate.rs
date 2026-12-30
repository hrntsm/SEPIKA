//! 下階のRC壁が先行した方向で上階の鋼架構を別途載荷する。元架構の採用結果は変更しない。
use super::*;
use sepika_design_jp::secondary::{
    holding_ds::{CapacityReview, DsGroupRecord, SeparateSteelAssessment},
    steel_ds::SteelStoryCheck,
};
use sepika_solver::nonlinear::pushover::WallShearExtension;

/// 下から0始まりの対象層。倍率は先にせん断終局に至った層のRC壁に適用する。
#[derive(Clone, Copy, Debug)]
pub struct SeparateDsSettings {
    pub layer: usize,
    pub factor: f64,
    pub drift_denom: f64,
    pub load_factor_limit: u8,
    /// 別途解析の確定ステップ。未指定なら最後の確定点を試算する。
    pub step: Option<u32>,
}

/// 元架構と別途解析の確定点。別途解析の層力はQuに使わない。
#[derive(Debug, serde::Serialize)]
pub struct SeparateDsTrial {
    pub layer: usize,
    pub direction: SeismicDir,
    pub sign: sepika_solver::nonlinear::pushover::PushoverSign,
    pub extension: WallShearExtension,
    pub walls: Vec<ElemId>,
    pub original: design::LayerCapacity,
    pub original_review: Option<CapacityReview>,
    pub original_group: DsGroupRecord,
    pub original_forces: StoryForceEvaluation,
    pub original_ds_run: String,
    pub original_ds_step: u32,
    pub qu_run: String,
    pub qu_step: u32,
    pub point: EvaluationPoint,
    pub response: PointRecord,
    pub drift_mm: f64,
    pub assessment: SeparateSteelAssessment,
}

impl HoldingModel<'_> {
    /// 元架構の同一方向・入力世代で検証した壁破壊と確認耐力から、別途解析の候補点を求める。
    pub fn separate_steel_ds(
        &self,
        base: &HoldingEvidence,
        source: &PushoverResult,
        check: Option<&SteelStoryCheck>,
        settings: SeparateDsSettings,
    ) -> Result<SeparateDsTrial, String> {
        let SeparateDsSettings {
            layer,
            factor,
            drift_denom,
            load_factor_limit,
            step,
        } = settings;
        let layers = self.original.layers();
        let model = self.expanded();
        let mut conditions = base.ds.conditions;
        let direction = conditions.push_dir;
        let sign = conditions.push_sign;
        let failure = source
            .validated_rc_wall_shear_break(model)?
            .ok_or("元架構のRC壁せん断終局が未確定です")?;
        let [lower] = failure.layers.as_slice() else {
            return Err("複数層の同時破壊は別途解析の対象外です".into());
        };
        let record = source.reference_response(direction, failure.step)?;
        let input = source
            .wall_run
            .as_ref()
            .and_then(|run| run.input_generation.as_ref())
            .ok_or("基本解析の入力世代がありません")?;
        if base.ds.purpose != EvaluationPurpose::Ds
            || base.capacity.purpose != EvaluationPurpose::HoldingCapacity
            || base.capacity.conditions.push_dir != direction
            || base.capacity.conditions.push_sign != sign
            || base.ds.run_id != record.run_id
            || record.sign != sign
            || failure.step != base.ds.step
            || source.has_brittle_break()
            || base.manual_rank.is_some()
            || !layers.get(layer).is_some_and(is_above_ground)
            || *lower >= layer
            || !sepika_design_jp::secondary::steel_ds::story_scopes(self.original)
                .contains_key(&layer)
        {
            return Err(
                "先行崩壊したRC壁の上にある未崩壊のS造階を自動判定する場合に限ります".into(),
            );
        }
        let original_group = base
            .groups
            .iter()
            .find(|g| g.layer == layer && g.noncollapsed)
            .ok_or("対象階は元架構の非崩壊階に限ります")?
            .clone();
        let original_forces = record
            .cuts
            .get(layer)
            .filter(|cut| cut.layer == layer)
            .ok_or("元架構の層力がありません")?
            .evaluate()?;
        let original = base
            .layers
            .iter()
            .find(|l| l.layer == layer)
            .ok_or("対象階の確認耐力がありません")?
            .comparison
            .as_ref()
            .map_err(Clone::clone)?
            .1
            .clone();
        if !drift_denom.is_finite() || drift_denom <= 1. || load_factor_limit == 0 {
            return Err("別途解析の終了目標が不正です".into());
        }
        let extension = WallShearExtension {
            layer: *lower,
            factor,
        };
        conditions.push_use_drift_angle = true;
        conditions.push_drift_denom = drift_denom;
        conditions.push_use_max_disp = false;
        conditions.push_min_stiffness_ratio = None;
        conditions.push_load_factor_limit = load_factor_limit;
        let mut run =
            crate::compute::run_pushover(self.original.clone(), conditions, sign, Some(extension))
                .map_err(|e| e.to_string())?;
        let mut generation = input.clone();
        generation.extend_from_slice(b"separate-steel-ds");
        generation.extend_from_slice(&(*lower as u64).to_le_bytes());
        generation.extend_from_slice(&(layer as u64).to_le_bytes());
        generation.extend_from_slice(&factor.to_le_bytes());
        generation.extend_from_slice(&drift_denom.to_le_bytes());
        generation.push(load_factor_limit);
        run.identify_wall_input(generation);
        let end = run.capacity_curve.last().ok_or("確定応答がありません")?;
        let mut point = run.evaluation_point(
            EvaluationPurpose::Ds,
            direction,
            step.unwrap_or(end.step),
            "非崩壊階の別途増分解析の確定点（崩壊形未確認）".into(),
        )?;
        point.use_resisting_forces = true;
        points::validate_story_records(model, layers.len(), &[(&point, &run)])?;
        let selected = design::confirmed_response(&run, &point, EvaluationPurpose::Ds)
            .map_err(|e| e.reason)?;
        if selected.sign != sign || point.run_id == record.run_id {
            return Err("別途解析と基本解析の加力符号又は実行識別が不整合です".into());
        }
        let lambda = run
            .steps
            .get(point.step as usize)
            .ok_or("別途解析の荷重係数がありません")?
            .load_factor;
        if !lambda.is_finite()
            || lambda
                <= source
                    .steps
                    .get(failure.step as usize)
                    .ok_or("基本解析の荷重係数がありません")?
                    .load_factor
        {
            return Err("別途解析は元架構の壁終局時より大きい荷重で評価してください".into());
        }
        let forces = run.evaluate_stories_by_layer(&point, EvaluationPurpose::Ds)?;
        for force in &forces {
            force.as_ref().map_err(Clone::clone)?;
        }
        let checks = check.map(|c| [(layer, c.for_other_point())].into());
        let evaluated = DsInput {
            model,
            wall_index: self.wall_index.as_ref(),
            run: &run,
            point: &point,
            capacity: None,
            failure_step: None,
            wall_break: None,
            other_collapse: false,
            frame: FrameType::RcWall,
            manual_rank: None,
            steel_checks: checks.as_ref(),
            wall_structure: false,
            registered_reviews: &[],
            column_unavailable: &[],
            column_ranks: &Default::default(),
            through_bars: &[],
            bond_for: &|_| RcBondAdoption::Pending("別途解析のRC部材は対象外".into()),
        }
        .evaluate(&layers, &[layer], &forces)?;

        let assessment = evaluated.separate_steel_assessment(layer, &run.termination, &original)?;
        let response = PointRecord::selected(
            HoldingRun {
                saved: false,
                run: &run,
                point: Some(&point),
                conditions,
                expected_generation: &point.input_generation,
            },
            &point,
            selected,
            forces,
        );
        let drift_mm = run
            .capacity_curve
            .iter()
            .find(|p| p.step == point.step)
            .and_then(|p| p.story_drift.get(layer))
            .copied()
            .filter(|d| d.is_finite())
            .ok_or("層間変位がありません")?;
        let walls = run
            .rc_wall_shear
            .as_ref()
            .ok_or("別途解析の壁記録がありません")?
            .checks
            .iter()
            .find(|s| s.step == point.step)
            .ok_or("別途解析の壁検定記録がありません")?
            .checks
            .iter()
            .filter(|c| c.layer == *lower)
            .map(|c| c.wall)
            .collect::<Vec<_>>();
        if walls.is_empty() {
            return Err("終局点を変更した壁がありません".into());
        }
        Ok(SeparateDsTrial {
            layer,
            direction,
            sign,
            extension,
            walls,
            original,
            original_review: base.capacity_review.clone(),
            original_group,
            original_forces,
            original_ds_run: record.run_id.clone(),
            original_ds_step: failure.step,
            qu_run: base.capacity.run_id.clone(),
            qu_step: base.capacity.step,
            point,
            response,
            drift_mm,
            assessment,
        })
    }
}
