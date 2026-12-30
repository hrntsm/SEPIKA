use super::step_record::StepRecorder;
use super::story_response::{wall_cut_group, ConfirmedStepResponse, StoryCut};
use super::{PushoverResult, PushoverSign, PushoverTermination};
use crate::statics::analysis::SeismicDir;
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementKind, LoadCase, Model};
use sepika_element::behavior::{Ctx, ElementBehavior, ElementUpdateError};
use sepika_element::factory::StrengthBasis;
use sepika_element::wall::static_face::{StaticWallFace, WallFaceForces};
use sepika_element::wall::wall_element::{RcWallShearParameters, WallElement};
use sepika_section::rc_wall_capacity::wall_shear_ultimate_pushover;

/// 同じ壁脚共通faceの確定応力と耐力。力は [N]、曲げは [Nmm]。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcWallShearCheck {
    pub wall: ElemId,
    pub layer: usize,
    pub compression_n: f64,
    pub moment_nmm: f64,
    pub shear_n: f64,
    pub ultimate_n: f64,
}

impl RcWallShearCheck {
    pub(super) fn excess_n(&self) -> f64 {
        self.shear_n.abs() - self.ultimate_n
    }

    /// 終局強度との力差が増分解析の数値許容差以内か。
    pub fn at_ultimate(&self) -> bool {
        self.ultimate_n.is_finite()
            && self.ultimate_n > 0.0
            && self.excess_n().abs() <= crate::common::newton::STATIC_NEWTON.tol * self.ultimate_n
    }

    fn extend_limit(&mut self, extension: Option<WallShearExtension>) -> Result<(), String> {
        if let Some(limit) = extension.filter(|limit| limit.layer == self.layer) {
            self.ultimate_n *= limit.factor;
            if limit.factor <= 1. || !self.ultimate_n.is_finite() {
                return Err("延長したRC壁せん断終局耐力が不正です".into());
            }
        }
        Ok(())
    }

    fn matches_face_check(&self, expected: &Self) -> bool {
        let equal = |a: f64, b: f64| {
            a.is_finite() && b.is_finite() && (a - b).abs() <= a.abs().max(b.abs()).max(1.0) * 1e-10
        };
        self.layer == expected.layer
            && equal(self.compression_n, expected.compression_n)
            && equal(self.moment_nmm, expected.moment_nmm)
            && equal(self.shear_n, expected.shear_n)
            && equal(self.ultimate_n, expected.ultimate_n)
    }
}

/// 最初にせん断破壊した壁と層の、0始まりの確定時点。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcWallShearBreak {
    pub step: u32,
    pub layers: Vec<usize>,
    pub walls: Vec<ElemId>,
}

/// 線材・層切断面と同じrun、入力世代、加力方向、確定stepのRC壁せん断照査。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct RcWallShearStep {
    pub run_id: String,
    pub input_sha256: Option<[u8; 32]>,
    pub direction: SeismicDir,
    pub sign: PushoverSign,
    pub step: u32,
    pub checks: Vec<RcWallShearCheck>,
}

/// 別途増分解析で指定層のRC壁のせん断終局点をひび割れ後の勾配上に延ばす。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct WallShearExtension {
    /// 下から0始まりの対象層。
    pub layer: usize,
    /// 各試行のせん断終局耐力に乗じる有限の倍率（1超）。
    pub factor: f64,
}

/// 増分解析のRC壁せん断照査と適用条件。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct RcWallShearHistory {
    /// 壁と同じ載荷経路で最初にせん断終局に達した指定RC線材。
    #[serde(default)]
    pub brittle_members: Vec<ElemId>,
    #[serde(default)]
    pub(super) selection: Option<Box<sepika_core::model::RcBrittleSelection>>,
    pub checks: Vec<RcWallShearStep>,
    pub eligible_walls: Vec<ElemId>,
    pub issues: Vec<(ElemId, String)>,
    pub first_break: Option<RcWallShearBreak>,
    #[serde(default)]
    pub upper: Option<RcWallShearUpper>,
    #[serde(default)]
    pub extension: Option<WallShearExtension>,
}

/// 確定壁脚に対応する左右側柱の局所断面力と軸力判定許容差。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct RcWallSideColumnFaces {
    axial_tolerance_n: f64,
    forces: Vec<(ElemId, [[f64; 6]; 2])>,
    #[serde(default)]
    compression: Vec<(ElemId, f64)>,
}

impl RcWallSideColumnFaces {
    /// 壁柱・側柱の確定断面におけるコンクリートの最大圧縮ひずみ比。重複・欠落・不正値は None。
    pub fn compression_ratio(&self, id: ElemId) -> Option<f64> {
        let mut entries = self.compression.iter().filter(|r| r.0 == id);
        let ratio = entries.next()?.1;
        (entries.next().is_none() && ratio.is_finite() && ratio >= 0.).then_some(ratio)
    }
}

fn concrete_compression(sections: &[sepika_element::behavior::FiberSectionState]) -> Option<f64> {
    let mut peak = 0.0_f64;
    if sections.is_empty() {
        return None;
    }
    for section in sections {
        let mut concrete = false;
        for sample in section
            .fibers
            .iter()
            .filter(|f| matches!(f.material, 0 | 4))
        {
            concrete = true;
            if !sample.strain.is_finite()
                || !sample.yield_ratio.is_finite()
                || sample.yield_ratio < 0.
            {
                return None;
            }
            if sample.strain < 0. {
                if sample.yield_ratio == 0. {
                    return None;
                }
                peak = peak.max(sample.yield_ratio);
            }
        }
        if !concrete {
            return None;
        }
    }
    Some(peak)
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct RcWallFaceTrial {
    pub(super) wall: ElemId,
    center: [f64; 6],
    side_columns: [[f64; 6]; 2],
}

/// 終局超過側の未確定試行における壁脚の元応答と層切断面。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct RcWallShearUpper {
    #[serde(default)]
    pub(super) members: Vec<super::PushoverMemberResponse>,
    pub(super) run_id: String,
    pub(super) lambda: f64,
    pub(super) axial_tolerance_n: f64,
    pub(super) walls: Vec<RcWallFaceTrial>,
    pub(super) cuts: Vec<StoryCut>,
}

/// 指定RC梁・柱の終局せん断耐力への初到達。層番号は下から0始まり、水平力は加力軸の符号付き [N]。
#[derive(Debug)]
pub struct BrittleQu {
    pub step: u32,
    pub members: Vec<ElemId>,
    pub forces_n: Vec<(usize, f64)>,
    pub restriction: Option<String>,
}

impl PushoverResult {
    /// 指定RC線材の確認範囲とその根拠。
    pub fn rc_wall_selection(&self) -> Option<&sepika_core::model::RcBrittleSelection> {
        self.rc_wall_shear.as_ref()?.selection.as_deref()
    }

    pub fn has_brittle_break(&self) -> bool {
        matches!(self.termination, PushoverTermination::RcBrittleBreak { .. })
            || self
                .rc_wall_shear
                .as_ref()
                .is_some_and(|h| !h.brittle_members.is_empty())
    }

    /// 確定履歴と超過側試行から初到達・層の釣合いを再照合する。
    pub fn brittle_qu(
        &self,
        model: &Model,
        dir: SeismicDir,
        check: super::BrittleCheck,
    ) -> Result<Option<BrittleQu>, String> {
        let invalid = || "指定RC梁・柱の初到達と確定履歴が不整合です".to_owned();
        if !self.has_brittle_break() {
            return Ok(None);
        }
        let history = self.rc_wall_shear.as_ref().ok_or_else(invalid)?;
        let sign = self.wall_run.as_ref().ok_or_else(invalid)?.sign;
        let selection = &model.stress_cfg.rc_brittle[super::brittle_index(dir, sign)];
        if history.selection.as_deref() != Some(selection) {
            return Err("解析時の脆性部材・対象層・確認根拠が現在の指定と異なります".into());
        }
        let step = u32::try_from(self.steps.len())
            .ok()
            .and_then(|n| n.checked_sub(1))
            .ok_or_else(invalid)?;
        let load = match self.termination {
            PushoverTermination::RcBrittleBreak { load_factor }
            | PushoverTermination::RcWallShearBreak { load_factor } => load_factor,
            _ => return Err(invalid()),
        };
        if selection.members.is_empty()
            || !load.is_finite()
            || load <= 0.
            || self.steps[step as usize].load_factor != load
            || self
                .confirmed_history
                .as_ref()
                .is_none_or(|h| h.len() != self.steps.len())
        {
            return Err(invalid());
        }
        for n in 0..step {
            let record = self.reference_response(dir, n)?;
            let lambda = self.steps[n as usize].load_factor;
            if !lambda.is_finite()
                || lambda < 0.
                || lambda >= self.steps[n as usize + 1].load_factor
                || check(model, &record.members, selection)?
                    .iter()
                    .any(|r| *r >= 1.)
            {
                return Err(invalid());
            }
        }
        let record = self.reference_response(dir, step)?;
        let ratios = check(model, &record.members, selection)?;
        let upper = history.upper.as_ref();
        let upper_ratios = upper
            .map(|u| check(model, &u.members, selection))
            .transpose()?;
        let mut members = Vec::new();
        let mut layers = std::collections::BTreeSet::new();
        for (i, item) in selection.members.iter().enumerate() {
            let r = *ratios.get(i).ok_or_else(invalid)?;
            if !r.is_finite() || r > 1. {
                return Err(invalid());
            }
            if super::driver::reached_brittle(
                r,
                upper_ratios.as_ref().and_then(|u| u.get(i).copied()),
            ) {
                members.push(item.elem);
                layers.insert(item.layer);
            }
        }
        if members.is_empty() || members != history.brittle_members {
            return Err(invalid());
        }
        let mut forces_n = Vec::new();
        for layer in layers {
            let cut = record
                .cuts
                .get(layer)
                .filter(|c| c.layer == layer)
                .ok_or_else(invalid)?;
            let (q, tol) = cut.balanced_shear()?;
            if let Some(u) = upper {
                let hi = u
                    .cuts
                    .get(layer)
                    .filter(|c| c.layer == layer)
                    .ok_or_else(invalid)?;
                let (q_upper, upper_tol) = hi.balanced_shear()?;
                if u.run_id != record.run_id
                    || !u.lambda.is_finite()
                    || u.lambda <= load
                    || !same_force(hi.reference_n, cut.reference_n)
                    || !same_force(
                        hi.external_n + hi.support_n,
                        cut.external_n + cut.support_n + (u.lambda - load) * cut.reference_n,
                    )
                    || (q_upper - q).abs() > tol.min(upper_tol)
                {
                    return Err(invalid());
                }
            }
            forces_n.push((layer, q));
        }
        let mut restriction = None;
        if record.cuts.len() != model.layers().len()
            || record
                .cuts
                .iter()
                .enumerate()
                .any(|(i, c)| c.layer != i || c.balanced_shear().is_err())
        {
            restriction.get_or_insert("全層の釣合いを確認できません".into());
        }
        self.validated_rc_wall_shear_break_reference(model)?;
        for wall in model.elements.iter().filter(|e| is_seismic_wall(e, model)) {
            if let Err(reason) = self
                .rc_wall_check_input(model, wall.id)
                .and_then(|input| self.verify_rc_wall_path(&input, step))
            {
                restriction.get_or_insert(reason);
            }
        }
        Ok(Some(BrittleQu {
            step,
            members,
            forces_n,
            restriction,
        }))
    }

    /// 終了時に記録した破壊候補。採用条件の判定は検証付きAPIで行う。
    pub fn rc_wall_shear_break(&self) -> Option<&RcWallShearBreak> {
        self.rc_wall_shear.as_ref()?.first_break.as_ref()
    }

    pub fn rc_wall_shear_issue(&self, elem: ElemId) -> Option<&str> {
        self.rc_wall_shear
            .as_ref()?
            .issues
            .iter()
            .find_map(|(wall, reason)| (*wall == elem).then_some(reason.as_str()))
    }

    /// 壁せん断照査を同時点の符号付き壁単体応答と照合する。確定せん断ゼロなら `Ok(None)`。
    pub fn validated_rc_wall_shear_at(
        &self,
        model: &Model,
        elem: ElemId,
        step: u32,
    ) -> Result<Option<&RcWallShearCheck>, String> {
        let input = self.rc_wall_check_input(model, elem)?;
        let (confirmed, record) = self.rc_wall_shear_step_at(step)?;
        self.verify_rc_wall_check(&input, confirmed, record)
    }

    /// 他の耐震壁も同時点の照査対象である破壊点。適用外の耐震壁がある場合はエラー。
    pub fn validated_rc_wall_shear_break(
        &self,
        model: &Model,
    ) -> Result<Option<&RcWallShearBreak>, String> {
        let Some(failure) = self.validated_rc_wall_shear_break_reference(model)? else {
            return Ok(None);
        };
        for elem in model
            .elements
            .iter()
            .filter(|elem| is_seismic_wall(elem, model) && !failure.walls.contains(&elem.id))
        {
            self.rc_wall_check_input(model, elem.id)
                .and_then(|input| self.verify_rc_wall_path(&input, failure.step))
                .map_err(|reason| {
                    format!(
                        "耐震壁 ID {} の先行破壊を除外できません。{reason}",
                        elem.id.0
                    )
                })?;
        }
        Ok(Some(failure))
    }

    /// 破壊壁と同じ確定stepの層切断を照合した参考値。架構全体の支配点には使えない。
    pub fn validated_rc_wall_shear_break_reference(
        &self,
        model: &Model,
    ) -> Result<Option<&RcWallShearBreak>, String> {
        let invalid = || "RC耐力壁のせん断破壊時点と最終確定履歴が不整合です".to_owned();
        if self
            .rc_wall_shear
            .as_ref()
            .is_some_and(|h| h.extension.is_some())
        {
            return Err("別途増分解析を元架構の壁破壊判定には使えません".into());
        }
        let failure = self.rc_wall_shear_break();
        let PushoverTermination::RcWallShearBreak { load_factor } = self.termination else {
            return failure.map_or(Ok(None), |_| Err(invalid()));
        };
        let failure = failure.ok_or_else(invalid)?;
        if failure.walls.is_empty()
            || failure.step as usize + 1 != self.steps.len()
            || self
                .steps
                .last()
                .is_none_or(|step| step.load_factor != load_factor)
            || !load_factor.is_finite()
        {
            return Err(invalid());
        }
        let (confirmed, record) = self.rc_wall_shear_step_at(failure.step)?;
        let history = self.rc_wall_shear.as_ref().ok_or_else(invalid)?;
        if history.checks.len() != self.steps.len()
            || history.checks.iter().enumerate().any(|(step, earlier)| {
                earlier.step as usize != step
                    || !earlier.same_run(record)
                    || !earlier.checks_unique()
                    || (earlier.step < failure.step
                        && earlier.checks.iter().any(|check| check.excess_n() >= 0.0))
            })
        {
            return Err(invalid());
        }
        let mut walls = std::collections::BTreeSet::new();
        let mut layers = std::collections::BTreeSet::new();
        for &wall in &failure.walls {
            let input = self.rc_wall_check_input(model, wall)?;
            let check = self
                .verify_rc_wall_path(&input, failure.step)?
                .filter(|check| check.at_ultimate())
                .ok_or_else(invalid)?;
            let cut = confirmed
                .cuts
                .get(check.layer)
                .filter(|cut| cut.layer == check.layer)
                .ok_or_else(invalid)?;
            cut.evaluate()?;
            let wall_response = self
                .wall_response_at(wall, failure.step)
                .map_err(|reason| reason.description().to_owned())?;
            let axis_projection = input.inplane_axis[record.direction.horizontal_index()];
            let projected_n = check.shear_n * axis_projection;
            if !walls.insert(wall)
                || !same_force(wall_response.qdir_n, projected_n)
                || !cut_has_wall_force(cut, wall, axis_projection, projected_n)
            {
                return Err(invalid());
            }
            if let Some(upper) = &history.upper {
                Self::verify_wall_upper(&input, upper, cut, record, load_factor, axis_projection)?;
            } else if check.excess_n() != 0.0 {
                return Err("RC耐力壁のせん断終局を挟む上限試行の記録がありません".into());
            }
            layers.insert(check.layer);
        }
        if layers.into_iter().ne(failure.layers.iter().copied()) {
            return Err(invalid());
        }
        Ok(Some(failure))
    }

    fn rc_wall_shear_step_at(
        &self,
        step: u32,
    ) -> Result<(&ConfirmedStepResponse, &RcWallShearStep), String> {
        let history = self
            .rc_wall_shear
            .as_ref()
            .ok_or("RC耐力壁のせん断照査履歴が未記録です。再解析してください")?;
        let mut rows = history.checks.iter().filter(|row| row.step == step);
        let row = rows
            .next()
            .ok_or("RC耐力壁の指定stepの照査履歴がありません")?;
        let confirmed = self.reference_response(row.direction, row.step)?;
        if rows.next().is_some()
            || row.run_id != confirmed.run_id
            || row.input_sha256 != confirmed.input_sha256
            || row.sign != confirmed.sign
            || !row.checks_unique()
        {
            return Err(
                "RC耐力壁のせん断照査と確定履歴のrun・入力・加力方向・stepが不整合です".into(),
            );
        }
        Ok((confirmed, row))
    }

    fn verify_wall_upper(
        input: &WallCheckInput,
        upper: &RcWallShearUpper,
        lower_cut: &StoryCut,
        lower: &RcWallShearStep,
        lower_load: f64,
        axis_projection: f64,
    ) -> Result<(), String> {
        let invalid = || "RC耐力壁のせん断終局を挟む上限試行の記録が不整合です".to_owned();
        let mut witnesses = upper.walls.iter().filter(|row| row.wall == input.id);
        let witness = witnesses.next().ok_or_else(invalid)?;
        let upper_cut = upper.cuts.get(input.layer).ok_or_else(invalid)?;
        let forces = input
            .face
            .recover_sections(witness.center, witness.side_columns)
            .map_err(|error| error.to_string())?;
        let trial = input
            .evaluate(forces, upper.axial_tolerance_n)?
            .filter(|trial| trial.issue.is_none() && trial.check.excess_n() > 0.0)
            .ok_or_else(invalid)?;
        let (upper_shear, upper_tolerance) = upper_cut.balanced_shear()?;
        let (lower_shear, lower_tolerance) = lower_cut.balanced_shear()?;
        let expected_external = lower_cut.external_n
            + lower_cut.support_n
            + (upper.lambda - lower_load) * lower_cut.reference_n;
        if upper.run_id != lower.run_id
            || !upper.lambda.is_finite()
            || upper.lambda <= lower_load
            || witnesses.next().is_some()
            || upper_cut.layer != lower_cut.layer
            || upper_cut.elevation_mm != lower_cut.elevation_mm
            || !same_force(upper_cut.reference_n, lower_cut.reference_n)
            || !same_force(
                upper_cut.external_n + upper_cut.support_n,
                expected_external,
            )
            || !cut_has_wall_force(
                upper_cut,
                input.id,
                axis_projection,
                trial.check.shear_n * axis_projection,
            )
            || (upper_shear - lower_shear).abs() > upper_tolerance.min(lower_tolerance)
        {
            return Err(invalid());
        }
        Ok(())
    }

    fn verify_rc_wall_path(
        &self,
        input: &WallCheckInput,
        last: u32,
    ) -> Result<Option<&RcWallShearCheck>, String> {
        for step in 0..last {
            let (confirmed, record) = self.rc_wall_shear_step_at(step)?;
            if self
                .verify_rc_wall_check(input, confirmed, record)?
                .is_some_and(|check| check.excess_n() >= 0.0)
            {
                return Err(format!(
                    "壁 ID {} は既に確定ステップ {} でせん断終局に達しています",
                    input.id.0, step
                ));
            }
        }
        let (confirmed, record) = self.rc_wall_shear_step_at(last)?;
        self.verify_rc_wall_check(input, confirmed, record)
    }

    fn rc_wall_check_input(&self, model: &Model, elem: ElemId) -> Result<WallCheckInput, String> {
        let data = model
            .element(elem)
            .filter(|wall| is_seismic_wall(wall, model))
            .filter(|wall| sepika_element::wall::misc_wall::is_rc_wall(wall, model));
        if self.rc_wall_shear_method != model.stress_cfg.rc_wall_shear_method
            || self
                .rc_wall_shear
                .as_ref()
                .is_none_or(|history| !history.eligible_walls.contains(&elem))
        {
            return Err(self.rc_wall_shear_issue(elem).map_or_else(
                || format!("壁 ID {} はせん断終局の適用範囲を確認していません", elem.0),
                str::to_owned,
            ));
        }
        WallCheckInput::new(
            model,
            data.ok_or_else(|| format!("壁 ID {} の耐震壁形状が不明です", elem.0))?,
        )
    }

    fn verify_rc_wall_check<'a>(
        &self,
        input: &WallCheckInput,
        confirmed: &ConfirmedStepResponse,
        row: &'a RcWallShearStep,
    ) -> Result<Option<&'a RcWallShearCheck>, String> {
        let elem = input.id;
        let invalid = || format!("壁 ID {} のせん断照査が同じ確定壁応答と不整合です", elem.0);
        let mut wall_rows = self
            .wall_history
            .as_deref()
            .unwrap_or_default()
            .iter()
            .filter(|wall| wall.step == row.step && wall.elem == elem);
        if wall_rows.nth(1).is_some() {
            return Err(invalid());
        }
        let wall = self
            .wall_response_at(elem, row.step)
            .map_err(|reason| format!("壁 ID {}: {}", elem.0, reason.description()))?;
        let check = row.checks.iter().find(|check| check.wall == elem);
        let mut origins = wall
            .virtual_column
            .as_ref()
            .ok_or_else(invalid)?
            .at
            .iter()
            .filter(|(position, _)| *position == 0.0);
        let (_, center) = origins.next().ok_or_else(invalid)?;
        let faces = confirmed.rc_wall_faces.as_ref().ok_or_else(invalid)?;
        let mut rows = faces.forces.iter().filter(|(id, _)| *id == elem);
        let (_, columns) = rows.next().ok_or_else(invalid)?;
        if origins.next().is_some() || rows.next().is_some() {
            return Err(invalid());
        }
        let forces = input
            .face
            .recover_sections(*center, *columns)
            .map_err(|error| error.to_string())?;
        let mut evaluated = input.evaluate(forces, faces.axial_tolerance_n)?;
        if let Some(expected) = &mut evaluated {
            if self
                .steps
                .get(row.step as usize)
                .is_some_and(|s| s.load_factor > 0.)
            {
                expected.check.extend_limit(
                    self.rc_wall_shear
                        .as_ref()
                        .and_then(|history| history.extension),
                )?;
            }
        }
        match (check, evaluated) {
            (None, None) if same_force(wall.qw_n, 0.0) => Ok(None),
            (Some(check), Some(expected))
                if expected.issue.is_none()
                    && check.excess_n() <= 0.0
                    && same_force(check.shear_n, wall.qw_n)
                    && check.matches_face_check(&expected.check) =>
            {
                Ok(Some(check))
            }
            _ => Err(invalid()),
        }
    }
}

impl RcWallShearStep {
    fn same_run(&self, other: &Self) -> bool {
        self.run_id == other.run_id
            && self.input_sha256 == other.input_sha256
            && self.direction == other.direction
            && self.sign == other.sign
    }

    fn checks_unique(&self) -> bool {
        let mut walls = std::collections::HashSet::new();
        self.checks.iter().all(|check| walls.insert(check.wall))
    }
}

fn same_force(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && (a - b).abs() <= a.abs().max(b.abs()).max(1.0) * 1e-6
}

fn cut_has_wall_force(cut: &StoryCut, wall: ElemId, axis_projection: f64, force_n: f64) -> bool {
    cut.forces.iter().any(|force| {
        force.elem == wall
            && force.group == wall_cut_group(axis_projection)
            && same_force(force.force_n, force_n)
    })
}

fn is_seismic_wall(elem: &sepika_core::model::ElementData, model: &Model) -> bool {
    matches!(elem.kind, ElementKind::Wall)
        && sepika_element::wall::misc_wall::wall_is_seismic(elem, model)
}

struct WallCheckInput {
    id: ElemId,
    layer: usize,
    inplane_axis: [f64; 3],
    face: StaticWallFace,
    parameters: RcWallShearParameters,
}

struct FaceCheck {
    check: RcWallShearCheck,
    issue: Option<String>,
}

impl WallCheckInput {
    fn new(model: &Model, elem: &sepika_core::model::ElementData) -> Result<Self, String> {
        let face = StaticWallFace::new(elem, model).map_err(|error| error.to_string())?;
        let parameters = WallElement::rc_wall_shear_parameters(
            elem,
            model,
            StrengthBasis::MaterialStrength,
            face.height_above_lower_beam_center_mm(),
        )?;
        let geometry =
            sepika_core::model::wall_element_geometry(elem, model).ok_or("壁形状が未解決です")?;
        let bottom = model.nodes[geometry.bottom[0].index()].coord[2];
        let top = model.nodes[geometry.top[0].index()].coord[2];
        let mut layers = model.layers().into_iter().filter(|layer| {
            let cut = (layer.bottom_sl_mm + layer.top_sl_mm) * 0.5;
            bottom < cut && cut < top
        });
        let layer = layers
            .next()
            .filter(|_| layers.next().is_none())
            .ok_or("壁を一つの層切断面へ対応付けられません")?
            .index;
        Ok(Self {
            id: elem.id,
            layer,
            inplane_axis: geometry.ex_bottom,
            face,
            parameters,
        })
    }

    fn evaluate(
        &self,
        forces: WallFaceForces,
        axial_tolerance_n: f64,
    ) -> Result<Option<FaceCheck>, String> {
        if !axial_tolerance_n.is_finite() || axial_tolerance_n < 0.0 {
            return Err("壁脚軸力の数値許容差が不正です".into());
        }
        // 壁柱下側の断面せん断力と、壁ばねの上辺伝達力は逆符号。
        let shear_n = -forces.shear_n;
        if shear_n == 0.0 {
            return Ok(None);
        }
        let mut input = self.parameters.capacity[usize::from(shear_n < 0.0)];
        let compression_n =
            if forces.compression_n < 0.0 && forces.compression_n >= -axial_tolerance_n {
                0.0
            } else {
                forces.compression_n
            };
        input.sigma_0 = compression_n / forces.physical_area_mm2;
        if !input.sigma_0.is_finite() {
            return Err("壁脚の平均圧縮応力度が非有限です".into());
        }
        input.shear_span_ratio = forces
            .shear_span_ratio()
            .ok_or("壁脚のせん断スパン比を求められません")?;
        let ultimate_n = wall_shear_ultimate_pushover(&input)?;
        let issue = if input.sigma_0
            > *sepika_section::rc_wall_capacity::wall_compression_range_mpa(input.fc).end()
        {
            Some(format!(
                "壁脚の平均圧縮応力度 {} N/mm² が耐力算定の適用範囲外です",
                input.sigma_0
            ))
        } else if !ultimate_n.is_finite() || ultimate_n <= self.parameters.crack_n {
            Some("試行せん断終局耐力がひび割れ強度を上回りません".into())
        } else {
            None
        };
        Ok(Some(FaceCheck {
            check: RcWallShearCheck {
                wall: self.id,
                layer: self.layer,
                compression_n,
                moment_nmm: forces.moment_nmm,
                shear_n,
                ultimate_n,
            },
            issue,
        }))
    }
}

struct Wall {
    input: WallCheckInput,
    position: usize,
    columns: [(ElemId, usize, f64); 2],
    initial_n: f64,
}

#[derive(Default)]
pub(super) struct RcWallShearSystem {
    walls: Vec<Wall>,
    pub(super) history: RcWallShearHistory,
    pub(super) trial: Vec<RcWallShearCheck>,
    pub(super) trial_issues: Vec<(ElemId, String)>,
    pub(super) trial_faces: Vec<RcWallFaceTrial>,
    pub(super) axial_tolerance_n: f64,
}

impl RcWallShearSystem {
    pub(super) fn new(
        model: &Model,
        behaviors: &mut [Box<dyn ElementBehavior>],
        gravity: &LoadCase,
        reference: &LoadCase,
        wall_capacities: &[(ElemId, [f64; 2])],
    ) -> Self {
        let mut system = Self::default();
        for (position, elem) in model.elements.iter().enumerate() {
            if !is_seismic_wall(elem, model)
                || !sepika_element::wall::misc_wall::is_rc_wall(elem, model)
            {
                continue;
            }
            let mut prepare = || {
                let input = WallCheckInput::new(model, elem)?;
                input
                    .face
                    .ensure_loads(std::slice::from_ref(gravity), true)?;
                input
                    .face
                    .ensure_loads(std::slice::from_ref(reference), false)?;
                let column = |(id, xi)| {
                    let location = model
                        .elements
                        .iter()
                        .position(|e| e.id == id)
                        .ok_or_else(|| format!("側柱 ID {} が解析モデルにありません", id.0))?;
                    Ok::<_, String>((id, location, xi))
                };
                let [left, right] = input.face.column_queries();
                let columns = [column(left)?, column(right)?];
                let initial_n = wall_capacities
                    .iter()
                    .find(|(id, _)| *id == elem.id)
                    .map(|(_, capacity)| capacity[0])
                    .ok_or("無せん断時の骨格初期値がありません")?;
                behaviors
                    .get_mut(position)
                    .ok_or("RC壁の解析要素がありません")?
                    .enable_coupled_rc_wall_shear(
                        input.parameters.crack_n,
                        input.parameters.beta_s,
                    )?;
                Ok(Wall {
                    input,
                    position,
                    columns,
                    initial_n,
                })
            };
            match prepare() {
                Ok(wall) => {
                    system.history.eligible_walls.push(wall.input.id);
                    system.walls.push(wall);
                }
                Err(reason) => system.history.issues.push((elem.id, reason)),
            }
        }
        system
    }

    pub(super) fn extend_layer(&mut self, extension: WallShearExtension) -> Result<(), String> {
        if !extension.factor.is_finite()
            || extension.factor <= 1.0
            || !self.walls.iter().any(|w| w.input.layer == extension.layer)
            || !self.history.issues.is_empty()
        {
            return Err("RC壁のせん断終局点を延長する層・倍率・照査条件が不正です".into());
        }
        self.history.extension = Some(extension);
        Ok(())
    }

    pub(super) fn update(
        &mut self,
        model: &Model,
        behaviors: &mut [Box<dyn ElementBehavior>],
        axial_tolerance_n: f64,
    ) -> Result<(), ElementUpdateError> {
        self.trial.clear();
        self.trial_issues.clear();
        self.trial_faces.clear();
        self.axial_tolerance_n = axial_tolerance_n;
        let ctx = Ctx { model };
        for wall in &self.walls {
            let mut columns = [[0.0; 6]; 2];
            let wall_id = wall.input.id;
            let error =
                |reason: String| ElementUpdateError::Other(format!("壁ID {}: {reason}", wall_id.0));
            for (force, (id, position, xi)) in columns.iter_mut().zip(wall.columns) {
                let response = behaviors
                    .get(position)
                    .ok_or_else(|| error(format!("側柱ID {} の解析要素がありません", id.0)))?
                    .state_frame_load_response()
                    .map_err(error)?
                    .ok_or_else(|| error(format!("側柱ID {} の実断面力がありません", id.0)))?;
                *force = response.section.at(xi).map_err(error)?;
            }
            let mut trial = None;
            let mut issue = None;
            let mut trial_center = None;
            behaviors
                .get_mut(wall.position)
                .ok_or_else(|| error("RC壁の解析要素がありません".into()))?
                .update_coupled_rc_wall_shear(&ctx, &mut |center| {
                    trial_center = Some(center);
                    trial = None;
                    issue = None;
                    let forces = wall
                        .input
                        .face
                        .recover_sections(center, columns)
                        .map_err(|error| error.to_string())?;
                    let Some(evaluated) = wall.input.evaluate(forces, axial_tolerance_n)? else {
                        return Ok(wall.initial_n);
                    };
                    issue = evaluated.issue;
                    let ultimate_n = evaluated.check.ultimate_n;
                    if issue.is_none() {
                        trial = Some(evaluated.check);
                    }
                    Ok(if ultimate_n > wall.input.parameters.crack_n {
                        ultimate_n
                    } else {
                        wall.initial_n
                    })
                })
                .map_err(|e| e.with_context(format!("壁ID {}・せん断復元力", wall_id.0)))?;
            self.trial_faces.push(RcWallFaceTrial {
                wall: wall_id,
                center: trial_center.ok_or_else(|| error("壁柱の試行断面力がありません".into()))?,
                side_columns: columns,
            });
            // 連成ばねの第2勾配を保つ。βsを固定して終局力を増すと元の終局点より前の応答まで変わる。
            if let Some(check) = &mut trial {
                check.extend_limit(self.history.extension).map_err(error)?;
            }
            self.trial.extend(trial);
            self.trial_issues
                .extend(issue.map(|reason| (wall_id, reason)));
        }
        Ok(())
    }

    pub(super) fn commit(
        &mut self,
        recorder: &mut StepRecorder<'_>,
        behaviors: &[Box<dyn ElementBehavior>],
    ) {
        let mut compression = Vec::new();
        for wall in &self.walls {
            let columns = wall.columns.map(|(id, index, _)| (id, index));
            for (id, index) in std::iter::once((wall.input.id, wall.position)).chain(columns) {
                if let Some(peak) = behaviors[index]
                    .fiber_section_states()
                    .and_then(|states| concrete_compression(&states))
                {
                    compression.push((id, peak));
                }
            }
        }
        let checks = std::mem::take(&mut self.trial);
        let faces = RcWallSideColumnFaces {
            compression,
            axial_tolerance_n: self.axial_tolerance_n,
            forces: self
                .trial_faces
                .drain(..)
                .map(|row| (row.wall, row.side_columns))
                .collect(),
        };
        self.history
            .checks
            .push(recorder.rc_wall_shear_step(checks, faces));
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::common::constraint::Reducer;
    use crate::nonlinear::pushover::story_response::ForceGroup;
    use crate::nonlinear::pushover::{
        pushover_analysis_recording_signed, DuctilityMethod, PushoverSign, PushoverTarget,
        PushoverTermination,
    };
    use crate::nonlinear::wall_reference::fixture;
    use crate::statics::analysis::SeismicDir;
    use sepika_core::dof::{Dof6Mask, DofMap};
    use sepika_core::ids::{LoadCaseId, NodeId};
    use sepika_core::model::{LoadCaseKind, LoadCombination, RcWallShearMethod};
    use sepika_core::section_shape::{RebarSize, SectionShape};

    #[test]
    fn wall_failure_uses_one_equilibrium_point_for_story_force_and_beta() {
        let mut model = fixture::expanded_model();
        for node in &mut model.nodes[2..] {
            node.coord[2] = 1700.0;
            node.restraint = Dof6Mask(0b111110);
        }
        model.stories[1].elevation = Some(1700.0);
        model.stories[1].weight_override = Some(20_000_000.0);
        model.stories[1].seismic_weight = Some(20_000_000.0);
        model.stress_cfg.rc_wall_shear_method = RcWallShearMethod::ArakawaMin;
        let Some(SectionShape::RcWall { thickness, bars }) = model.sections[2].shape.as_mut()
        else {
            panic!("壁断面がありません");
        };
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.012));
        // せん断抵抗が手計算できる線形ばねを並列に置き、壁だけのβu=1を避ける。
        let spring_stiffness = 12_000.0;
        for side in 0..2 {
            let mut spring = model.elements[side].clone();
            spring.id = ElemId(model.elements.len() as u32);
            spring.kind = ElementKind::NodalSpring;
            spring.section = None;
            spring.spring = Some([0.0, spring_stiffness, spring_stiffness, 0.0, 0.0, 0.0]);
            model.elements.push(spring);
        }
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        for sign in [PushoverSign::Positive, PushoverSign::Negative] {
            let solve = |limit| {
                pushover_analysis_recording_signed::<crate::mechanics::Mechanics>(
                    &model,
                    &dofmap,
                    &reducer,
                    SeismicDir::X,
                    sign,
                    5,
                    PushoverTarget::from_max_disp(limit),
                    &[],
                    DuctilityMethod::default(),
                )
                .expect("壁の終局まで増分解析できる")
            };
            let mut result = solve(500.0);
            result.identify_wall_input(vec![1]);
            let reached = result
                .validated_rc_wall_shear_break(&model)
                .unwrap()
                .unwrap_or_else(|| {
                    panic!(
                        "{} {:?} {:?}",
                        result.termination.describe(),
                        result.steps.last(),
                        result.rc_wall_shear.as_ref().map(|r| r.checks.last())
                    )
                });
            assert_eq!(reached.walls, [ElemId(4)]);
            assert_eq!(reached.layers, [0]);
            assert!(matches!(
                result.termination,
                PushoverTermination::RcWallShearBreak { .. }
            ));
            assert_eq!(reached.step as usize + 1, result.steps.len());
            assert_eq!(result.target_qu_step(&model), Ok(None));
            let crossed = solve(0.5 * (result.steps[0].top_disp + result.steps[1].top_disp).abs());
            assert_eq!(crossed.termination, PushoverTermination::TargetReached);
            assert_eq!(
                crossed.target_qu_step(&model),
                Ok(Some(crossed.capacity_curve.last().unwrap().step))
            );
            assert!(crossed
                .validated_rc_wall_shear_break(&model)
                .unwrap()
                .is_none());
            let check = result
                .validated_rc_wall_shear_at(&model, ElemId(4), reached.step)
                .unwrap()
                .unwrap();
            assert!(check.at_ultimate());
            assert_eq!(check.shear_n.signum(), sign.factor());
            let compression_stress = check.compression_n / 1_332_000.0;
            let lambda = (check.moment_nmm.abs() / (check.shear_n.abs() * 4600.0)).clamp(1.0, 3.0);
            let a_t = 10.0 * std::f64::consts::PI * 11.0_f64.powi(2);
            let p_te = 100.0 * a_t / (270.0 * 4300.0);
            let expected_qu = (0.053 * p_te.powf(0.23) * 42.0 / (lambda + 0.12)
                + 0.85 * (295.0_f64 * 0.004 * 180.0 / 270.0).sqrt()
                + 0.1 * compression_stress)
                * 270.0
                * (4300.0 * 7.0 / 8.0);
            assert!((check.ultimate_n - expected_qu).abs() < 1e-7);
            let step = &result.steps[reached.step as usize];
            let expected_story = expected_qu + (2.0 * spring_stiffness * step.top_disp).abs();
            let evaluated = result.confirmed_history.as_ref().unwrap()[reached.step as usize].cuts
                [0]
            .evaluate()
            .unwrap();
            assert!((evaluated.qu_n.abs() - expected_story).abs() < 12.0);
            assert!((evaluated.beta_u - expected_qu / expected_story).abs() < 1e-5);
            assert!((step.load_factor * 5.0).fract().abs() > 1e-3);
        }
    }

    pub(in crate::nonlinear::pushover) fn cantilever_model() -> Model {
        let mut model = fixture::expanded_model();
        for node in &mut model.nodes[2..] {
            node.coord[2] = 5600.0;
            node.restraint = Dof6Mask(0b101010);
        }
        model.stories[1].elevation = Some(5600.0);
        model.stories[1].weight_override = Some(20_000_000.0);
        model.stories[1].seismic_weight = Some(20_000_000.0);
        model.stress_cfg.rc_wall_shear_method = RcWallShearMethod::ArakawaMin;
        for gravity in &mut model.load_cases[0].nodal {
            gravity.values[2] = -1_500_000.0;
        }
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(1),
            name: "P".into(),
            kind: LoadCaseKind::Live,
            nodal: Vec::new(),
            member: Vec::new(),
        });
        model.combinations.push(LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "G + P".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
        });
        model.ultimate_gravity_combination = Some(0);
        let Some(SectionShape::RcColumnRect { rebar, .. }) = model.sections[0].shape.as_mut()
        else {
            panic!("RC側柱断面がありません");
        };
        rebar.main_dia = RebarSize::DiameterMm(35.0);
        let Some(SectionShape::RcWall { thickness, bars }) = model.sections[2].shape.as_mut()
        else {
            panic!("壁断面がありません");
        };
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.012));
        let mut spring = model.elements[0].clone();
        spring.id = ElemId(5);
        spring.kind = ElementKind::NodalSpring;
        spring.section = None;
        spring.spring = Some([0.0, 24_000.0, 24_000.0, 0.0, 0.0, 0.0]);
        model.elements.push(spring);
        model
    }

    fn run(model: &Model, sign: PushoverSign) -> PushoverResult {
        run_to(model, sign, 500.0)
    }

    fn run_to(model: &Model, sign: PushoverSign, disp_mm: f64) -> PushoverResult {
        analyze(model, sign, disp_mm, None).unwrap()
    }

    fn analyze(
        model: &Model,
        sign: PushoverSign,
        disp_mm: f64,
        extension: Option<WallShearExtension>,
    ) -> Result<PushoverResult, super::super::PushoverError> {
        let dofmap = DofMap::build(model);
        let reducer = Reducer::build(model, &dofmap);
        let mut result = super::super::pushover_with_brittle_check::<crate::mechanics::Mechanics>(
            model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            sign,
            5,
            PushoverTarget::default_load_factor_limit(),
            PushoverTarget::from_max_disp(disp_mm),
            &model.combinations[0].terms,
            false,
            DuctilityMethod::default(),
            None,
            extension,
        )?;
        result.identify_wall_input(vec![1]);
        Ok(result)
    }

    #[test]
    fn separate_wall_limit_preserves_response_until_failure_in_both_signs() {
        let model = cantilever_model();
        for sign in [PushoverSign::Positive, PushoverSign::Negative] {
            let original = run(&model, sign);
            let extended = analyze(
                &model,
                sign,
                500.,
                Some(WallShearExtension {
                    layer: 0,
                    factor: 1.05,
                }),
            )
            .unwrap();
            let stop = original.rc_wall_shear_break().unwrap().step;
            let later = extended
                .rc_wall_shear_break()
                .unwrap_or_else(|| panic!("{:?}", extended.termination))
                .step;
            assert!(later > stop);
            // 終局の探索で細分する前の共通の荷重点を比較する。
            for lambda in [0.2, 0.4, 0.6, 0.8] {
                let disp = |r: &PushoverResult| {
                    r.steps
                        .iter()
                        .find(|s| (s.load_factor - lambda).abs() < 1e-9)
                        .unwrap()
                        .top_disp
                };
                assert_eq!(disp(&original), disp(&extended));
            }
            let state = &extended.steps[later as usize];
            let shear_n = sign.factor() * 4_000_000. * state.load_factor - 24_000. * state.top_disp;
            assert!((shear_n.abs() - 1.05 * cantilever_capacity_n(3_000_000., 5300.)).abs() < 25.);
            let check = extended
                .validated_rc_wall_shear_at(&model, ElemId(4), later)
                .unwrap()
                .unwrap();
            assert!(check.at_ultimate());
            assert!(extended.validated_rc_wall_shear_break(&model).is_err());
            assert!(extended.target_qu_step(&model).is_err());
            assert!(extended
                .evaluation_point(
                    super::super::story_response::EvaluationPurpose::HoldingCapacity,
                    SeismicDir::X,
                    later,
                    "試算".into()
                )
                .is_err());
        }
    }

    #[test]
    fn separate_wall_limit_rejects_missing_layer_and_invalid_multiplier() {
        let model = cantilever_model();
        for (layer, factor) in [(1, 2.), (0, 1.), (0, 0.), (0, f64::NAN), (0, f64::INFINITY)] {
            assert!(analyze(
                &model,
                PushoverSign::Positive,
                500.,
                Some(WallShearExtension { layer, factor })
            )
            .is_err());
        }
    }

    #[test]
    fn lower_wall_extension_allows_upper_steel_brace_to_reach_its_tensile_limit() {
        use sepika_core::ids::{MaterialId, SectionId, StoryId};
        use sepika_core::model::{FrameSectionUse, StoryStructure};
        let mut model = cantilever_model();
        for node in &mut model.nodes[2..] {
            node.restraint = Dof6Mask(0b111110);
        }
        let mut roof = model.nodes[3].clone();
        roof.id = NodeId(4);
        roof.coord[2] += 3000.;
        roof.story = Some(StoryId(2));
        model.nodes.push(roof);
        let mut story = model.stories[1].clone();
        story.node_ids = vec![NodeId(4)];
        story.id = StoryId(2);
        story.name = "RF".into();
        story.elevation = Some(8600.);
        story.structure = StoryStructure::S;
        model.stories.push(story);
        let steel = super::super::tests::single_column_model(235., 20_000_000.);
        for (i, area, fy) in [(0, 7500., 235.), (1, 5000., 490.)] {
            let mut material = steel.materials[0].clone();
            material.id = MaterialId(3 + i);
            material.fy = Some(fy);
            material.strength_factor = Some(1.);
            let mut section = steel.sections[0].clone();
            section.id = SectionId(3 + i);
            section.frame_use = Some(FrameSectionUse::Brace);
            section.area = area;
            section.material = Some(material.id);
            let mut brace = steel.elements[0].clone();
            brace.id = ElemId(6 + i);
            brace.nodes[0] = NodeId(2);
            brace.nodes[1] = NodeId(4);
            brace.kind = ElementKind::Brace;
            brace.local_axis.ref_vector = [0., 1., 0.];
            brace.section = Some(section.id);
            model.materials.push(material);
            model.sections.push(section);
            model.elements.push(brace);
        }
        let base = run(&model, PushoverSign::Positive);
        let trial = analyze(
            &model,
            PushoverSign::Positive,
            500.,
            Some(WallShearExtension {
                layer: 0,
                factor: 2.,
            }),
        )
        .unwrap();
        let upper = |r: &PushoverResult| {
            r.confirmed_history.as_ref().unwrap().last().unwrap().cuts[1]
                .evaluate()
                .unwrap()
        };
        let before = upper(&base);
        let after = upper(&trial);
        assert!(
            base.rc_wall_shear_break().is_some(),
            "{:?}",
            base.termination
        );
        assert!(
            before.brace_n < 2_350_000. && after.brace_n > 2_350_000.,
            "{before:?} {after:?} {:?}",
            trial.termination
        );
        let initial = base
            .member_response
            .iter()
            .find(|m| m.elem == ElemId(6))
            .unwrap();
        assert!((initial.horizontal_force - 0.6 * before.brace_n).abs() < 2.);
        let first = trial
            .member_response
            .iter()
            .find(|m| m.elem == ElemId(6))
            .unwrap();
        assert!(
            (first.horizontal_force - 1_410_000.).abs() < 1.,
            "{first:?}"
        );
        assert!((after.beta_u - 1.).abs() < 1e-8);
    }

    pub(in crate::nonlinear::pushover) fn cantilever_capacity_n(
        compression_n: f64,
        span_mm: f64,
    ) -> f64 {
        let p_te = 100.0 * 10.0 * std::f64::consts::PI * 17.5_f64.powi(2) / (270.0 * 4300.0);
        (0.053 * p_te.powf(0.23) * 42.0 / (span_mm / 4600.0 + 0.12)
            + 0.85 * (295.0_f64 * 0.004 * 180.0 / 270.0).sqrt()
            + 0.1 * compression_n / 1_332_000.0)
            * 270.0
            * (4300.0 * 7.0 / 8.0)
    }

    #[test]
    fn wall_face_actions_and_capacity_match_cantilever_equilibrium_with_gravity() {
        let model = cantilever_model();
        for sign in [PushoverSign::Positive, PushoverSign::Negative] {
            let result = run(&model, sign);
            let failure = result
                .validated_rc_wall_shear_break(&model)
                .unwrap()
                .unwrap_or_else(|| panic!("{}", result.termination.describe()));
            let state = &result.steps[failure.step as usize];
            let check = result
                .validated_rc_wall_shear_at(&model, ElemId(4), failure.step)
                .unwrap()
                .unwrap();
            let expected_compression_n = 3_000_000.0;
            let expected_story_n = sign.factor() * 4_000_000.0 * state.load_factor;
            let expected_shear_n = expected_story_n - 24_000.0 * state.top_disp;
            let expected_moment_nmm = expected_shear_n * 5300.0;
            let expected_ultimate_n = cantilever_capacity_n(expected_compression_n, 5300.);
            assert!(
                (check.compression_n - expected_compression_n).abs() < 20.0,
                "{check:?}"
            );
            assert!((check.shear_n - expected_shear_n).abs() < 20.0, "{check:?}");
            assert!(
                (check.moment_nmm.abs() - expected_moment_nmm.abs()).abs() < 120_000.0,
                "{check:?}"
            );
            assert!(
                (check.ultimate_n - expected_ultimate_n).abs() < 20.0,
                "{check:?}"
            );
            let cut = &result.confirmed_history.as_ref().unwrap()[failure.step as usize].cuts[0];
            let force = cut.evaluate().unwrap();
            assert!((force.qu_n - expected_story_n).abs() < 20.0);
            assert!((force.beta_u - expected_shear_n / expected_story_n).abs() < 1e-5);
        }
    }

    #[test]
    fn 圧縮履歴はコンクリートの圧縮側だけで全断面の最大を採る() {
        use sepika_element::behavior::{FiberSectionState, FiberStateSample};
        let fiber = |material, strain, yield_ratio| FiberStateSample {
            material,
            strain,
            yield_ratio,
            area: 1.,
            y: 0.,
            z: 0.,
        };
        let mut sections = [
            FiberSectionState {
                xi: 0.,
                fibers: vec![
                    fiber(0, -0.001, 0.5),
                    fiber(0, 0.003, 1.5),
                    fiber(1, -0.004, 2.),
                ],
            },
            FiberSectionState {
                xi: 1.,
                fibers: vec![fiber(0, -0.0016, 0.8)],
            },
        ];
        assert_eq!(concrete_compression(&sections), Some(0.8));
        sections[0].fibers[0].strain = f64::NAN;
        assert_eq!(concrete_compression(&sections), None);
        sections[0].fibers.clear();
        assert_eq!(concrete_compression(&sections), None);
    }

    #[test]
    fn rejects_unbound_or_conflicting_wall_failure_evidence() {
        let model = cantilever_model();
        let result = run(&model, PushoverSign::Positive);
        let json = serde_json::to_vec(&result).unwrap();
        let result: PushoverResult = serde_json::from_slice(&json).unwrap();
        let step = result
            .validated_rc_wall_shear_break(&model)
            .unwrap()
            .unwrap()
            .step as usize;
        type Tamper = fn(&mut PushoverResult, usize);
        let changes: [Tamper; 18] = [
            |run, step| {
                run.rc_wall_shear.as_mut().unwrap().checks[step]
                    .run_id
                    .push('x')
            },
            |run, step| {
                run.rc_wall_shear.as_mut().unwrap().checks[step].input_sha256 = Some([2; 32])
            },
            |run, _| {
                for row in &mut run.rc_wall_shear.as_mut().unwrap().checks {
                    row.input_sha256 = Some([2; 32]);
                }
            },
            |run, _| {
                for row in &mut run.rc_wall_shear.as_mut().unwrap().checks {
                    row.run_id.push('x');
                }
            },
            |run, step| run.rc_wall_shear.as_mut().unwrap().checks[step].direction = SeismicDir::Y,
            |run, step| {
                run.rc_wall_shear.as_mut().unwrap().checks[step].sign = PushoverSign::Negative
            },
            |run, step| run.rc_wall_shear.as_mut().unwrap().checks[step].checks[0].shear_n *= -1.0,
            |run, step| {
                run.rc_wall_shear.as_mut().unwrap().checks[step].checks[0].compression_n += 500.0
            },
            |run, step| {
                run.rc_wall_shear.as_mut().unwrap().checks[step].checks[0].moment_nmm += 500_000.0
            },
            |run, step| {
                run.rc_wall_shear.as_mut().unwrap().checks[step].checks[0].ultimate_n += 0.25
            },
            |run, step| run.confirmed_history.as_mut().unwrap()[step].rc_wall_faces = None,
            |run, step| {
                let records = &mut run.rc_wall_shear.as_mut().unwrap().checks[..step];
                records
                    .iter_mut()
                    .find(|record| !record.checks.is_empty())
                    .unwrap()
                    .checks
                    .clear();
            },
            |run, _| run.rc_wall_shear.as_mut().unwrap().upper = None,
            |run, _| {
                run.rc_wall_shear
                    .as_mut()
                    .unwrap()
                    .upper
                    .as_mut()
                    .unwrap()
                    .cuts[0]
                    .external_n += 100.0;
            },
            |run, step| {
                let history = &mut run.rc_wall_shear.as_mut().unwrap().checks;
                history.push(history[step].clone());
            },
            |run, _| run.rc_wall_shear.as_mut().unwrap().first_break = None,
            |run, _| {
                run.rc_wall_shear
                    .as_mut()
                    .unwrap()
                    .first_break
                    .as_mut()
                    .unwrap()
                    .step -= 1
            },
            |run, step| {
                run.confirmed_history.as_mut().unwrap()[step].cuts[0]
                    .forces
                    .iter_mut()
                    .find(|force| force.elem == ElemId(4))
                    .unwrap()
                    .group = ForceGroup::Frame
            },
        ];
        for change in changes {
            let mut invalid = result.clone();
            change(&mut invalid, step);
            assert!(invalid.validated_rc_wall_shear_break(&model).is_err());
        }

        let mut mixed = model.clone();
        for mut node in model.nodes.iter().cloned() {
            node.id.0 += 4;
            node.coord[0] = 15_000.0 + 0.35 * node.coord[0];
            mixed.nodes.push(node);
        }
        for mut elem in model.elements[..5].iter().cloned() {
            elem.id.0 += 6;
            for node in &mut elem.nodes {
                node.0 += 4;
            }
            mixed.elements.push(elem);
        }
        assert!(result
            .validated_rc_wall_shear_break_reference(&mixed)
            .unwrap()
            .is_some());
        let reason = result.validated_rc_wall_shear_break(&mixed).unwrap_err();
        assert!(reason.contains("耐震壁 ID 10 の先行破壊"), "{reason}");
    }

    #[test]
    fn perpendicular_wall_can_fail_with_zero_projected_story_force() {
        let model = cantilever_model();
        let mut result = run(&model, PushoverSign::Positive);
        let step = result.rc_wall_shear_break().unwrap().step as usize;
        let history = result.rc_wall_shear.as_mut().unwrap();
        let perpendicular_cut = |cut: &mut StoryCut| {
            for force in &mut cut.forces {
                force.group = ForceGroup::Frame;
                force.force_n = if force.elem == ElemId(5) {
                    cut.external_n
                } else {
                    0.0
                };
            }
        };
        for row in &mut history.checks {
            row.direction = SeismicDir::Y;
        }
        for row in result.confirmed_history.as_mut().unwrap() {
            row.direction = SeismicDir::Y;
            perpendicular_cut(&mut row.cuts[0]);
        }
        perpendicular_cut(&mut history.upper.as_mut().unwrap().cuts[0]);
        for row in result.wall_history.as_mut().unwrap() {
            row.response.as_mut().unwrap().qdir_n = 0.0;
        }
        let failure = result
            .validated_rc_wall_shear_break(&model)
            .unwrap()
            .unwrap();
        assert_eq!(failure.walls, [ElemId(4)]);
        assert_eq!(failure.layers, [0]);
        let cut = &mut result.confirmed_history.as_mut().unwrap()[step].cuts[0];
        assert_eq!(cut.evaluate().unwrap().beta_u, 0.0);
        cut.forces
            .iter_mut()
            .find(|force| force.elem == ElemId(4))
            .unwrap()
            .force_n += 150.0;
        cut.forces
            .iter_mut()
            .find(|force| force.elem == ElemId(5))
            .unwrap()
            .force_n -= 150.0;
        assert!(cut.evaluate().is_ok());
        assert!(result.validated_rc_wall_shear_break(&model).is_err());
    }

    #[test]
    fn wall_stops_when_the_backbone_or_compression_limit_is_exceeded() {
        let model = cantilever_model();
        let input = WallCheckInput::new(&model, &model.elements[4]).unwrap();
        let issue = |stress_mpa| {
            input
                .evaluate(
                    WallFaceForces {
                        compression_n: stress_mpa * 1_332_000.0,
                        shear_n: 100_000.0,
                        moment_nmm: 530_000_000.0,
                        physical_area_mm2: 1_332_000.0,
                        depth_mm: 4600.0,
                    },
                    0.,
                )
                .unwrap()
                .unwrap()
                .issue
        };
        assert!(issue(-30.0).unwrap().contains("ひび割れ強度"));
        assert!(issue(9.61).unwrap().contains("平均圧縮応力度"));
        assert!(issue(-0.2).is_none());
    }

    #[test]
    fn wall_tension_reduces_strength_and_warns_once_for_confirmed_steps() {
        let mut model = cantilever_model();
        for gravity in &mut model.load_cases[0].nodal {
            gravity.values[2] = -60_000.0;
        }
        let spring = &mut model.elements[5];
        spring.nodes[1] = NodeId(3);
        spring.spring = Some([500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let result = run_to(&model, PushoverSign::Negative, 3.0);
        assert!(
            result.steps.last().unwrap().load_factor >= 0.2,
            "{:?}",
            result.termination
        );
        let warnings = result.analysis_diagnostics(&model);
        let mut tension = warnings.iter().filter(|row| row.code == "D06064");
        assert!(tension.next().unwrap().message.contains("壁 #4"));
        assert!(tension.next().is_none());
        let last = result
            .validated_rc_wall_shear_at(&model, ElemId(4), result.steps.len() as u32 - 1)
            .unwrap()
            .unwrap();
        let cut = &result
            .confirmed_history
            .as_ref()
            .unwrap()
            .last()
            .unwrap()
            .cuts[0];
        let diagonal = cut
            .forces
            .iter()
            .find(|force| force.elem == ElemId(5))
            .unwrap();
        let compression_n = 120_000.0 + diagonal.force_n * (5600.0 / 4000.0);
        assert!(compression_n < 0.0);
        let span_mm = (last.moment_nmm / last.shear_n).abs();
        assert!(
            (last.ultimate_n - cantilever_capacity_n(compression_n, span_mm)).abs() < 20.0,
            "{last:?}"
        );
        assert!((last.compression_n - compression_n).abs() < 2.0, "{last:?}");
    }
}
