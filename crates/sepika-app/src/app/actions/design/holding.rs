use super::super::*;
use crate::app::result_validity::{
    holding_analysis_model, holding_point_at_wall_failure, rc_wall_shear_limit_reason,
};
use sepika_design_jp::secondary::holding_capacity::{HoldingCapacityResult, MemberRank};
use sepika_design_jp::ultimate::RcBondAdoption;
use sepika_solver::nonlinear::pushover::story_response::ForceGroup;

mod rc_column;

type HoldingCalculation = Result<(HoldingCapacityResult, Vec<MemberRank>), String>;

#[derive(Default)]
struct HoldingOutput {
    source: Option<HoldingCapacitySource>,
    shortfalls: Vec<String>,
    noncollapsed: Vec<NoncollapsedStoryDs>,
    beta_u: Vec<f64>,
    wall_details: Vec<String>,
    column_details: Vec<String>,
    column_unavailable: Vec<String>,
}

impl NoncollapsedStoryDs {
    pub(crate) const CAUTION: &'static str = "非崩壊階の設計用Dsは最初の崩壊時点の応力で算定。追加水平力による別途評価を省いているため、Ds・Qunを過小評価する場合があります。非崩壊階のQu・合否は別途確認してください。";

    pub(crate) fn description(&self) -> String {
        let value = match &self.design {
            Ok(demand) => {
                let qun = match &demand.qun_n {
                    Ok(n) => format!("Qun={:.3} kN", n / 1000.0),
                    Err(reason) => format!("Qun未算定（{reason}）"),
                };
                format!("βu={:.6}、設計用Ds={:.3}、{qun}", demand.beta_u, demand.ds)
            }
            Err(reason) => format!("設計用Ds未算定（{reason}）"),
        };
        format!(
            "層{} 非崩壊階 {:?} {:?} step {}: {value}（run={}）",
            self.layer + 1,
            self.direction,
            self.sign,
            self.step,
            self.run_id
        )
    }
}

#[derive(Debug)]
struct RcWallDsGeometry {
    plate: sepika_core::ids::WallPlateId,
    clear_length_mm: f64,
    clear_height_mm: f64,
    columns: [(ElemId, f64, f64); 2],
}

fn rc_wall_ds_geometry(
    wall: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
    plate_id: Option<sepika_core::ids::WallPlateId>,
) -> Result<RcWallDsGeometry, String> {
    use sepika_core::model::{MaterialCategory, SupportMemberId};
    use sepika_core::section_shape::SectionShape;
    let plate_id = plate_id.ok_or("壁版の対応が不明です")?;
    let plate = model.wall_plate(plate_id).ok_or("壁版が未解決です")?;
    if !plate.openings.is_empty() {
        return Err(format!(
            "壁版 ID {}: 開口付きのDs判定は未対応です",
            plate_id.0
        ));
    }
    let parent = model
        .wall_regions
        .iter()
        .find(|r| r.wall_plate_ids.contains(&plate_id))
        .ok_or("壁領域が未解決です")?;
    if parent.wall_plate_ids.as_slice() != [plate_id] || !model.wall_plate_covers_region(plate) {
        return Err(format!(
            "壁版 ID {}: 単独壁と壁単体Qの負担範囲を確認できません",
            plate_id.0
        ));
    }
    let assignment = model
        .wall_plate_assignment_region(plate_id)
        .ok_or("壁版割当領域が未解決です")?;
    let g = sepika_core::model::wall_element_geometry(wall, model).ok_or("壁幾何が不正です")?;
    let points =
        [g.bottom[0], g.bottom[1], g.top[1], g.top[0]].map(|id| model.nodes[id.index()].coord);
    if points.iter().flatten().any(|v| !v.is_finite()) {
        return Err("壁の座標が非有限です".into());
    }
    if points[0][2] != points[1][2]
        || points[2][2] != points[3][2]
        || !(0..2)
            .all(|axis| points[0][axis] == points[3][axis] && points[1][axis] == points[2][axis])
    {
        return Err("矩形・同一鉛直面以外の壁は未対応です".into());
    }
    let nodes = [g.bottom[0], g.bottom[1], g.top[1], g.top[0]];
    let mut supports = Vec::new();
    for i in 0..4 {
        let candidates: Vec<_> = assignment
            .boundary
            .iter()
            .filter_map(|edge| {
                let SupportMemberId::Primary(id) = edge.support else {
                    return None;
                };
                let e = model.element(id)?;
                (e.nodes.len() == 2
                    && e.nodes.contains(&nodes[i])
                    && e.nodes.contains(&nodes[(i + 1) % 4]))
                .then_some(e)
            })
            .collect();
        if candidates.len() != 1 {
            return Err("周辺の主架構支持材を一意に解決できません".into());
        }
        supports.push(candidates[0]);
    }
    let mut columns = [(ElemId(0), 0.0, 0.0); 2];
    for (side, edge_index) in [3, 1].into_iter().enumerate() {
        let column = supports[edge_index];
        if sepika_design_jp::MemberKind::of_element(column, model)
            != sepika_design_jp::MemberKind::Column
        {
            return Err(format!("側柱 ID {}: 柱用途を確認できません", column.id.0));
        }
        for other in model
            .wall_assignment_regions
            .regions
            .iter()
            .filter(|r| r.id != assignment.id)
        {
            let Some(other_plate) = other.assignment.plate() else {
                continue;
            };
            if parent.wall_plate_ids.contains(&other_plate) {
                continue;
            }
            if other
                .boundary
                .iter()
                .any(|e| e.support == SupportMemberId::Primary(column.id))
            {
                return Err(format!(
                    "壁版 ID {}・側柱 ID {}: 壁版 ID {}と共有する側柱は未対応です",
                    plate_id.0, column.id.0, other_plate.0
                ));
            }
        }
        let section = model
            .element_section(column)
            .ok_or("側柱の断面が未設定です")?;
        let material = model
            .element_material(column)
            .ok_or("側柱の材料が未設定です")?;
        if material.category != MaterialCategory::Concrete
            || material.fc.filter(|v| v.is_finite() && *v > 0.0).is_none()
        {
            return Err(format!("側柱 ID {}: RC材料またはFcが不正です", column.id.0));
        }
        let (area, diameter) = match section.shape.as_ref() {
            Some(SectionShape::RcColumnRect { b, d, .. })
                if [*b, *d].iter().all(|v| v.is_finite() && *v > 0.0) =>
            {
                (b * d, b.min(*d))
            }
            Some(SectionShape::RcColumnCircle { d, .. }) if d.is_finite() && *d > 0.0 => {
                (std::f64::consts::PI * d * d / 4.0, *d)
            }
            _ => {
                return Err(format!(
                    "側柱 ID {}: RC柱の実断面寸法が不明または未対応です",
                    column.id.0
                ))
            }
        };
        columns[side] = (column.id, area, diameter);
    }
    let mut faces = [0.0; 4];
    for i in 0..4 {
        let section = model
            .element_section(supports[i])
            .ok_or("周辺材断面が未設定です")?;
        if ![section.width, section.depth]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err(format!(
                "周辺材 ID {}: 実断面寸法が不正です",
                supports[i].id.0
            ));
        }
        let material = model
            .element_material(supports[i])
            .ok_or("周辺材材料が未設定です")?;
        if material.category != MaterialCategory::Concrete
            || material.fc.filter(|v| v.is_finite() && *v > 0.0).is_none()
        {
            return Err(format!(
                "周辺材 ID {}: RC材料またはFcが不正です",
                supports[i].id.0
            ));
        }
        let direction = match i {
            0 => [0.0, 0.0, 1.0],
            1 => g.ex_bottom.map(|v| -v),
            2 => [0.0, 0.0, -1.0],
            _ => g.ex_bottom,
        };
        faces[i] = sepika_core::face_distance::wall_support_face(
            model,
            SupportMemberId::Primary(supports[i].id),
            direction,
        )?;
        if !faces[i].is_finite() || faces[i] <= 0.0 {
            return Err(format!(
                "周辺材 ID {}: 実フェース距離が不正です",
                supports[i].id.0
            ));
        }
    }
    let clear_length_mm = g.lw - faces[1] - faces[3];
    let clear_height_mm = points[3][2] - points[0][2] - faces[0] - faces[2];
    if ![clear_length_mm, clear_height_mm]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    {
        return Err("壁板の内法寸法が非正または非有限です".into());
    }
    Ok(RcWallDsGeometry {
        plate: plate_id,
        clear_length_mm,
        clear_height_mm,
        columns,
    })
}

pub(super) fn is_rc_wall_girder(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
) -> bool {
    use sepika_core::structure_kind::{member_structure_kind, StructureKind};
    use sepika_design_jp::MemberKind;

    matches!(
        MemberKind::try_of_element(elem, model),
        Ok(MemberKind::Girder)
    ) && member_structure_kind(model, elem) == StructureKind::Rc
        && sepika_element::frame::beam::is_elastic_wall_girder(model, elem)
}

fn holding_rank_members<'a>(
    model: &'a sepika_core::model::Model,
    layers: &'a [sepika_core::model::Layer],
) -> impl Iterator<Item = (&'a sepika_core::model::ElementData, usize)> {
    use sepika_core::model::ElementKind;
    model.elements.iter().filter_map(move |elem| {
        if !matches!(
            elem.kind,
            ElementKind::Wall | ElementKind::Beam | ElementKind::Brace { .. }
        ) || is_rc_wall_girder(model, elem)
        {
            return None;
        }
        let story = elem
            .nodes
            .iter()
            .filter_map(|id| model.node(*id)?.story)
            .max()?;
        let layer = layers
            .iter()
            .find(|layer| layer.top == story && crate::summary::is_above_ground(layer))?;
        Some((elem, layer.index))
    })
}

fn holding_group_for_member(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    cut_group: Option<ForceGroup>,
) -> Option<ForceGroup> {
    use sepika_core::{model::ElementKind, section_shape::SectionShape};
    if cut_group == Some(ForceGroup::Frame)
        && matches!(elem.kind, ElementKind::Wall)
        && model
            .element_section(elem)
            .is_some_and(|section| matches!(section.shape, Some(SectionShape::RcWall { .. })))
    {
        return None;
    }
    Some(cut_group.unwrap_or(ForceGroup::Frame))
}

impl App {
    pub(crate) fn rc_column_holding_report(&self) -> Vec<String> {
        use sepika_solver::statics::analysis::SeismicDir;
        [SeismicDir::X, SeismicDir::Y]
            .into_iter()
            .flat_map(|direction| {
                let bonds = self.rc_bond_adoptions(direction, self.core.analysis_cfg.push_sign);
                rc_column::evaluate_columns_for_direction(self, direction, true, &|id| {
                    bonds.for_member(id)
                })
            })
            .flat_map(|checks| checks.details)
            .collect()
    }

    pub(crate) fn holding_rank_member_ids(
        model: &sepika_core::model::Model,
    ) -> std::collections::HashSet<ElemId> {
        let expanded = holding_analysis_model(model);
        let layers = model.layers();
        holding_rank_members(&expanded, &layers)
            .map(|(elem, _)| elem.id)
            .collect()
    }

    /// 保有水平耐力の層別判定と採用ランクを返す。条件未確認時は対象と不足理由を返す。
    pub fn compute_holding_capacity(&mut self) -> HoldingCalculation {
        self.compute_holding_capacity_with_wall_failure().0
    }

    pub(crate) fn target_capacity_shortfalls(&self) -> Vec<String> {
        use sepika_solver::nonlinear::pushover::PushoverTermination;
        let dir = self.core.scoped.pushover_view_dir;
        if !self.core.scoped.results.as_ref().is_some_and(|bundle| {
            bundle
                .pushover_for_dir(dir)
                .into_iter()
                .chain(bundle.holding_evaluations.iter().map(|e| &e.run))
                .any(|run| {
                    run.termination == PushoverTermination::TargetReached
                        && run.capacity_evaluation.is_some()
                })
        }) {
            return Vec::new();
        }
        let mut output = HoldingOutput::default();
        let _ = self.evaluate_holding(&mut output);
        output.shortfalls
    }

    pub(crate) fn compute_holding_capacity_with_wall_failure(
        &mut self,
    ) -> (HoldingCalculation, Vec<String>) {
        let (candidate, stories, shortfalls) = self.compute_holding_with_stories();
        let mut details = Vec::new();
        if !stories.is_empty() {
            details.push(NoncollapsedStoryDs::CAUTION.to_owned());
            details.extend(stories.iter().map(NoncollapsedStoryDs::description));
        }
        let candidate = match candidate {
            Ok(candidate) => candidate,
            Err(reason) => {
                let reasons = shortfalls.into_iter().chain([reason]).collect::<Vec<_>>();
                return (Err(reasons.join("\n")), details);
            }
        };
        let same_step = self
            .core
            .scoped
            .holding_capacity_source
            .as_ref()
            .is_some_and(|source| {
                source.other_collapse.is_some()
                    && self.current_rc_wall_report_run().is_some_and(|run| {
                        run.has_brittle_break()
                            && run.steps.len() == source.ds_point.step as usize + 1
                    })
            });
        let wall_failure_ds: Vec<_> = self
            .core
            .scoped
            .holding_capacity_source
            .iter()
            .flat_map(|source| {
                candidate
                    .0
                    .stories
                    .iter()
                    .zip(&source.ds_forces)
                    .filter(|(_, force)| {
                        source.other_collapse.is_some()
                            || source.rc_wall_failure_layers.contains(&force.layer)
                    })
                    .map(|(story, force)| {
                        let collapse = match &source.other_collapse {
                            None => "RC耐力壁せん断破壊",
                            Some(_) if same_step => "指定RC部材破壊と同時の崩壊",
                            Some(_) => "別途確認した先行崩壊",
                        };
                        format!(
                            "層{} {collapse} step {}: Qu={:.3} kN、βu={:.6}、Ds候補={:.3}",
                            force.layer + 1,
                            source.ds_point.step,
                            force.qu_n.abs() / 1000.0,
                            force.beta_u,
                            story.ds,
                        )
                    })
            })
            .collect();
        details.extend(wall_failure_ds);
        let mut reasons = self.holding_reasons(&self.core.scoped.ds_column_unavailable);
        if reasons.is_empty() {
            (Ok(candidate), details)
        } else {
            reasons.splice(0..0, shortfalls);
            self.core.scoped.holding_capacity_source = None;
            self.core.scoped.ds_beta_u_by_story.clear();
            self.core.scoped.ds_wall_details.clear();
            (Err(reasons.join("\n")), details)
        }
    }

    fn holding_reasons(&self, column_unavailable: &[String]) -> Vec<String> {
        let mut reasons = self.holding_adoption_unavailable_reasons();
        if let Some(reason) = self.holding_ds_conditions_unavailable_reason() {
            reasons.push(reason);
        }
        reasons.extend_from_slice(column_unavailable);
        reasons
    }

    /// 現在の加力方向・符号で最初の崩壊時の非崩壊階を下階から返す。共通の解析状態が不正なら全体をエラーとする。
    /// 部分・局部崩壊後の追加水平力を仮定しないため、Ds・Qunを過小評価する場合がある。
    pub fn noncollapsed_story_design_ds(&self) -> Result<Vec<NoncollapsedStoryDs>, String> {
        let mut output = HoldingOutput::default();
        let candidate = self.evaluate_holding(&mut output);
        if output.noncollapsed.is_empty() {
            candidate?;
        }
        Ok(output.noncollapsed)
    }

    #[cfg(test)]
    pub(in crate::app) fn compute_unconfirmed_holding_capacity(&mut self) -> HoldingCalculation {
        self.compute_holding_with_stories().0
    }

    fn compute_holding_with_stories(
        &mut self,
    ) -> (HoldingCalculation, Vec<NoncollapsedStoryDs>, Vec<String>) {
        let mut output = HoldingOutput::default();
        let candidate = self
            .apply_rigid_zones_for_analysis()
            .and_then(|()| self.evaluate_holding(&mut output));
        let scoped = &mut self.core.scoped;
        scoped.holding_capacity_source = output.source;
        scoped.ds_beta_u_by_story = output.beta_u;
        scoped.ds_beta_u_unavailable = false;
        scoped.ds_rank_fallback_stories.clear();
        scoped.ds_wall_details = output.wall_details;
        scoped.ds_column_details = output.column_details;
        scoped.ds_column_unavailable = output.column_unavailable;
        (candidate, output.noncollapsed, output.shortfalls)
    }

    fn evaluate_holding(&self, output: &mut HoldingOutput) -> HoldingCalculation {
        use sepika_core::section_shape::SectionShape;
        use sepika_design_jp::secondary::ds_group::{
            ds_rc, ds_steel, member_group, rank_index_for_group, rc_wall_tau_over_fc, rc_wall_type,
            steel_brace_type, GroupType,
        };
        use sepika_design_jp::secondary::holding_capacity::check_holding_capacity_at_state;
        use sepika_design_jp::secondary::member_rank::worst_rank;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let view_dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let bonds = self.rc_bond_adoptions(view_dir, sign);
        let [column_ds, column_qu] =
            rc_column::evaluate_columns_for_direction(self, view_dir, false, &|id| {
                bonds.for_member(id)
            });
        output.column_details = column_ds
            .details
            .into_iter()
            .chain(column_qu.details)
            .collect();
        output.column_unavailable = column_ds
            .unavailable
            .into_iter()
            .chain(column_qu.unavailable)
            .collect();
        for elem in &self.core.model.elements {
            if !matches!(
                elem.kind,
                sepika_core::model::ElementKind::Beam
                    | sepika_core::model::ElementKind::Brace { .. }
            ) {
                continue;
            }
            let Some(sec) = self.core.model.element_section(elem) else {
                continue;
            };
            if elem_is_steel(elem, &self.core.model) {
                let material = self.core.model.element_material(elem);
                sepika_design_jp::material_strength::section_steel_f(sec, material)
                    .map_err(|reason| format!("部材 {:?}・断面 {:?}: {reason}", elem.id, sec.id))?;
            }
        }

        if self.core.model.stories.is_empty() {
            return Err(
                "階が未定義です。解析タブの「準備計算 実行」を行ってください。".to_string(),
            );
        }
        if self.core.model.constraints.iter().any(|constraint| {
            matches!(
                constraint,
                sepika_core::model::Constraint::RigidDiaphragm {
                    ci_override: Some(_),
                    ..
                }
            )
        }) {
            return Err("指定 Ci の副剛床を含む必要耐力用地震力 Qud は未対応です。副系統の C0=1.0 に対する適用条件を確認していません。".to_string());
        }
        if self.core.analysis_cfg.ai_mode == AiMode::SemiPrecise {
            return Err("精算周期による必要耐力用地震力 Qud は未対応です。Rt ただし書の適用証拠と採用 Rt の検証を保存していません。".to_string());
        }
        let layers = self.core.model.layers();
        let t = self.design_seismic_period()?;
        let qud = sepika_solver::statics::analysis::seismic_distribution_for_model(
            &self.core.model,
            sepika_solver::statics::analysis::SeismicCfg {
                c0: 1.0,
                ..self.core.analysis_cfg.seismic_cfg(view_dir)
            },
            t,
        )
        .map_err(|e| format!("必要耐力用地震力 Qud を算定できません: {e}"))?
        .qi;
        let n_stories = layers.len();

        let saved_evaluations = self
            .core
            .scoped
            .results
            .as_ref()
            .map(|b| &b.holding_evaluations);
        let saved_ds = saved_evaluations.and_then(|entries| {
            entries.iter().find(|e| {
                e.point.direction == view_dir
                    && e.point.purpose == EvaluationPurpose::Ds
                    && result_validity::holding_run_sign(&e.run) == sign
            })
        });
        let saved_capacity = saved_evaluations.and_then(|entries| {
            entries.iter().find(|e| {
                e.point.direction == view_dir
                    && e.point.purpose == EvaluationPurpose::HoldingCapacity
                    && result_validity::holding_run_sign(&e.run) == sign
            })
        });
        if saved_ds.is_some_and(|entry| !self.holding_evaluation_is_current(entry)) {
            return Err("Ds判定用の評価点の方向・生成入力が現在の計算入力と一致しません".into());
        }
        let mut dependencies = vec![
            ResultInputKey::Pushover(view_dir),
            ResultInputKey::Static(StaticCaseKey::Seismic(view_dir)),
        ];
        if saved_ds.is_some_and(|ds| {
            saved_capacity.is_some()
                || ds.run.rc_wall_shear_break().is_some()
                || ds.run.has_brittle_break()
        }) {
            dependencies.retain(|key| !matches!(key, ResultInputKey::Pushover(_)));
        }
        let reasons: Vec<_> = dependencies
            .into_iter()
            .filter_map(|key| self.require_result_input(key).err())
            .collect();
        if !reasons.is_empty() {
            return Err(reasons.join("\n"));
        }
        let latest = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.pushover_for_dir(view_dir))
            .filter(|run| result_validity::holding_run_sign(run) == sign);
        let po = saved_ds
            .map(|e| &e.run)
            .or(latest)
            .ok_or("対象方向・符号の増分解析結果がありません。増分解析を実行してください")?;
        if let Some(reason) = rc_wall_shear_limit_reason(po) {
            return Err(reason);
        }
        let evaluation_model = holding_analysis_model(&self.core.model);
        let evaluation_model = evaluation_model.as_ref();
        let wall_break = po.validated_rc_wall_shear_break(evaluation_model)?;
        let failure_step = result_validity::validated_shear_step(evaluation_model, po, view_dir)?;
        if failure_step.is_none() {
            if let Some(run) = saved_capacity.map(|e| &e.run).or(latest) {
                run.target_qu_step(evaluation_model)?;
            }
        }
        let earlier_other_collapse = match (saved_ds, failure_step) {
            (Some(saved), Some(step)) => saved.earlier_other_collapse(evaluation_model, step)?,
            _ => None,
        };
        if po.has_brittle_break() && earlier_other_collapse.is_none() {
            return Err("指定RC梁・柱の初到達だけではDsを算定できません。Ds判定用の解析を保存し、同時点または先行する崩壊形を別途確認してください".into());
        }
        let rc_wall_failure = wall_break.filter(|wall| {
            earlier_other_collapse.is_none_or(|other| other.point.step == wall.step)
        });
        let ds_conditions = saved_ds.map_or(self.core.analysis_cfg, |e| e.conditions);
        self.core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.seismic(view_dir))
            .ok_or_else(|| {
                "静的解析結果がありません。地震静的(Ai)を実行してください。".to_string()
            })?;

        let is_rc_frame = matches!(
            self.core.design_frame,
            sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame
                | sepika_design_jp::secondary::holding_capacity::FrameType::RcWall
        );
        let include_noncollapsed = failure_step.is_some() && is_rc_frame;
        let above_ground: Vec<_> = layers
            .iter()
            .filter(|layer| crate::summary::is_above_ground(layer))
            .filter(|layer| {
                earlier_other_collapse.map_or_else(
                    || rc_wall_failure.is_none_or(|failure| failure.layers.contains(&layer.index)),
                    |other| other.scope.includes_layer(layer.index),
                )
            })
            .collect();
        if above_ground.is_empty() {
            if rc_wall_failure.is_some() {
                return Err("RC耐力壁のせん断破壊が支配した地上階がありません".into());
            }
            return Err("必要保有水平耐力を評価する地上階がありません".into());
        }
        let above_ground_indices: Vec<_> = above_ground.iter().map(|layer| layer.index).collect();
        let metrics = crate::summary::seismic_story_metrics_for_dir(self, view_dir);

        if metrics.len() != n_stories || qud.len() != n_stories {
            return Err("評価点の層指標・必要耐力用地震力の層数が現在モデルと一致しません".into());
        }

        if sepika_core::wall_expand::model_has_wall_plates_to_expand(&self.core.model) {
            let generation = po
                .wall_run
                .as_ref()
                .and_then(|run| run.input_generation.as_ref())
                .ok_or_else(|| {
                    "壁応答の入力識別情報がありません。増分解析を再実行してください".to_string()
                })?;
            if *generation
                != self
                    .result_input_with_settings(&ResultInputKey::Pushover(view_dir), ds_conditions)
            {
                return Err("壁応答の生成入力が現在の計算入力と一致しません".into());
            }
        }
        if !include_noncollapsed {
            for layer in &above_ground {
                metrics[layer.index].fes.as_ref().map_err(Clone::clone)?;
            }
        }
        let selected_ds_point = saved_ds
            .map(|e| &e.point)
            .or(po.ds_evaluation.as_ref())
            .ok_or("Ds判定用の評価点を明示してください")?;
        let ds_selection = if let Some(other) = earlier_other_collapse {
            po.confirmed_response(selected_ds_point, EvaluationPurpose::Ds)?;
            let mut point = other.point.clone();
            point
                .member_capacities_n
                .clone_from(&selected_ds_point.member_capacities_n);
            std::borrow::Cow::Owned(point)
        } else {
            holding_point_at_wall_failure(
                evaluation_model,
                po,
                selected_ds_point,
                EvaluationPurpose::Ds,
            )?
        };
        let ds_point = ds_selection.as_ref();
        let (capacity_po, capacity_selection, capacity_conditions) = if failure_step.is_some() {
            let mut point = ds_point.clone();
            point.purpose = EvaluationPurpose::HoldingCapacity;
            point.member_capacities_n.clear();
            (po, std::borrow::Cow::Owned(point), ds_conditions)
        } else {
            let run = saved_capacity
                .map(|e| &e.run)
                .or(latest)
                .ok_or("対象方向・符号の保有耐力比較用増分解析結果がありません")?;
            if let Some(reason) = rc_wall_shear_limit_reason(run) {
                return Err(reason);
            }
            if run.has_brittle_break() {
                return Err("DsとQuに同じ指定RC梁・柱の破壊時のrunを採用してください".into());
            }
            if run
                .validated_rc_wall_shear_break(evaluation_model)?
                .is_some()
            {
                return Err("保有耐力比較用runだけでRC耐力壁がせん断破壊しています。DsとQuに同じ破壊時のrunを採用してください".into());
            }
            let point = saved_capacity
                .map(|e| &e.point)
                .or(run.capacity_evaluation.as_ref())
                .ok_or("保有耐力比較用の評価点を明示してください")?;
            (
                run,
                std::borrow::Cow::Borrowed(point),
                saved_capacity.map_or(self.core.analysis_cfg, |e| e.conditions),
            )
        };
        let capacity_point = capacity_selection.as_ref();
        capacity_po.validate_target_qu_step(evaluation_model, capacity_point.step)?;
        for (point, conditions) in [
            (ds_point, ds_conditions),
            (capacity_point, capacity_conditions),
        ] {
            if point.direction != view_dir
                || point.input_generation
                    != self
                        .result_input_with_settings(&ResultInputKey::Pushover(view_dir), conditions)
            {
                return Err("評価点の方向・生成入力が現在の計算入力と一致しません".into());
            }
        }
        let ds_response = po.confirmed_response(ds_point, EvaluationPurpose::Ds)?;
        let layer_forces = po.evaluate_stories_by_layer(ds_point, EvaluationPurpose::Ds)?;
        if !include_noncollapsed {
            for &i in &above_ground_indices {
                layer_forces[i].as_ref().map_err(Clone::clone)?;
            }
        }
        for (point, run) in [(ds_point, po), (capacity_point, capacity_po)] {
            let record = run.confirmed_response(point, point.purpose)?;
            if record.cuts.len() != n_stories {
                return Err("評価点の層数が現在モデルと一致しません".into());
            }
            for cut in &record.cuts {
                let expected: std::collections::HashSet<_> = evaluation_model
                    .elements
                    .iter()
                    .filter(|e| !matches!(e.kind, sepika_core::model::ElementKind::PanelZone))
                    .filter(|e| {
                        e.nodes
                            .iter()
                            .filter_map(|n| evaluation_model.nodes.get(n.index()))
                            .any(|n| n.coord[2] > cut.elevation_mm)
                            && e.nodes
                                .iter()
                                .filter_map(|n| evaluation_model.nodes.get(n.index()))
                                .any(|n| n.coord[2] < cut.elevation_mm)
                    })
                    .map(|e| e.id)
                    .collect();
                let recorded: std::collections::HashSet<_> =
                    cut.forces.iter().map(|f| f.elem).collect();
                if expected != recorded {
                    return Err("層切断面の物理要素履歴がモデルと一致しません".into());
                }
            }
        }
        for elem in evaluation_model
            .elements
            .iter()
            .filter(|e| matches!(e.kind, sepika_core::model::ElementKind::Wall))
        {
            for (point, run) in [(ds_point, po), (capacity_point, capacity_po)] {
                run.wall_response_at(elem.id, point.step)
                    .map_err(|reason| format!("壁要素 {:?}: {}", elem.id, reason.description()))?;
            }
        }
        let mechanism = po.mechanism_at(ds_point, evaluation_model)?;
        let capacity_curve = capacity_po
            .capacity_curve
            .iter()
            .find(|p| p.step == capacity_point.step)
            .ok_or("比較評価点の変形履歴がありません")?;
        if capacity_curve.story_drift.len() != n_stories {
            return Err("評価点の層力・層間変位の層数が現在モデルと一致しません".into());
        }
        if capacity_curve
            .story_drift
            .iter()
            .any(|drift| !drift.is_finite())
        {
            return Err("選定状態の層間変位が非有限です".into());
        }
        let ds_step = ds_point.step;
        let resp_by_elem: std::collections::HashMap<_, _> =
            ds_response.members.iter().map(|r| (r.elem, *r)).collect();
        let mut cb_members: Vec<Vec<(u8, f64)>> = vec![Vec::new(); n_stories];
        let mut wall_members: Vec<Vec<(u8, f64)>> = vec![Vec::new(); n_stories];

        let mut per_story = vec![Vec::new(); n_stories];
        let mut member_ranks = Vec::new();
        let mut rank_errors = vec![None; n_stories];
        let mut bond_failures = std::collections::HashSet::new();
        let mut manual_fd = vec![false; n_stories];
        let mut bond_pending = vec![Vec::new(); n_stories];
        let mut qu_holds = Vec::new();
        for (elem, idx) in holding_rank_members(evaluation_model, &layers) {
            if !matches!(
                evaluation_model
                    .element_section(elem)
                    .and_then(|s| s.shape.as_ref()),
                Some(
                    SectionShape::RcBeamRect { .. }
                        | SectionShape::RcColumnRect { .. }
                        | SectionShape::RcColumnCircle { .. }
                )
            ) {
                continue;
            }
            let label = format!(
                "層{} RC部材 ID {} {view_dir:?}{}",
                idx + 1,
                elem.id.0,
                sign.label()
            );
            let reason = match bonds.for_member(elem.id) {
                RcBondAdoption::Confirmed => continue,
                RcBondAdoption::Pending(reason) => {
                    let hold =
                        format!("{label} 付着未確認のため部材種別・Ds・Qunの採用保留（{reason}）");
                    bond_pending[idx].push(hold.clone());
                    hold
                }
                RcBondAdoption::Failed(reason) => {
                    bond_failures.insert(elem.id);
                    manual_fd[idx] = true;
                    format!("{label} 付着不適合・設計上FD（{reason}）。抵抗喪失時点は未確認")
                }
            };
            if above_ground_indices.contains(&idx) {
                qu_holds.push(format!("{reason}。Quの採用保留"));
            }
        }
        if self.core.design_rank_auto {
            let expanded_storage;
            let wall_index;
            let model: &sepika_core::model::Model =
                if sepika_core::wall_expand::model_has_wall_plates_to_expand(&self.core.model) {
                    let (expanded, index, _wall_report) =
                        sepika_core::wall_expand::expand_wall_elements(&self.core.model);
                    wall_index = index;
                    expanded_storage = expanded;
                    &expanded_storage
                } else {
                    wall_index = Default::default();
                    &self.core.model
                };
            let rank_members: Vec<_> = holding_rank_members(model, &layers)
                .filter(|(_, layer)| {
                    include_noncollapsed
                        || wall_break.is_none()
                        || above_ground_indices.contains(layer)
                })
                .map(|(elem, layer)| {
                    let cut_group = ds_response
                        .cuts
                        .iter()
                        .flat_map(|cut| &cut.forces)
                        .find(|force| force.elem == elem.id)
                        .map(|force| force.group);
                    (
                        elem,
                        layer,
                        holding_group_for_member(model, elem, cut_group),
                    )
                })
                .collect();
            let mut capacities_by_member = std::collections::HashMap::new();
            for &(elem, q) in &ds_point.member_capacities_n {
                capacities_by_member
                    .entry(elem)
                    .and_modify(|v| *v = None)
                    .or_insert_with(|| (q.is_finite() && q > 0.0).then_some(q));
            }
            let mut computed = std::collections::HashSet::new();
            let mut classify = |elem: &sepika_core::model::ElementData,
                                idx: usize,
                                group: Option<ForceGroup>|
             -> Result<(), String> {
                if group.is_some() && capacities_by_member.get(&elem.id) == Some(&None) {
                    return Err("部材群の耐力入力が重複・非有限・非正です".into());
                }
                let Some(sec) = elem.section.and_then(|sid| model.sections.get(sid.index())) else {
                    if matches!(elem.kind, sepika_core::model::ElementKind::Wall) {
                        return Err(format!("壁要素 {:?}: 断面が未設定です", elem.id));
                    }
                    return Ok(());
                };
                let Some(mat) = model.element_material(elem) else {
                    if matches!(elem.kind, sepika_core::model::ElementKind::Wall) {
                        return Err(format!("壁要素 {:?}: 材料が未設定です", elem.id));
                    }
                    if elem
                        .section
                        .and_then(|sid| model.sections.get(sid.index()))
                        .is_some_and(|section| {
                            matches!(
                                section.shape,
                                Some(
                                    SectionShape::RcBeamRect { .. }
                                        | SectionShape::RcColumnRect { .. }
                                        | SectionShape::RcColumnCircle { .. }
                                )
                            )
                        })
                    {
                        return Err(format!(
                            "部材 {:?}・断面 {:?}: 材料が未設定です",
                            elem.id,
                            elem.section.unwrap()
                        ));
                    }
                    return Ok(());
                };
                let rebar_mat = model.element_rebar_material(elem);
                let shear_mat = model.element_shear_rebar_material(elem);
                let is_brace_elem =
                    matches!(elem.kind, sepika_core::model::ElementKind::Brace { .. })
                        || (!matches!(elem.kind, sepika_core::model::ElementKind::Wall)
                            && sepika_design_jp::MemberKind::of_element(elem, model)
                                == sepika_design_jp::MemberKind::Brace);
                let elem_steel = elem_is_steel(elem, model);
                if let Some(reason) = sepika_core::model::wall_steel_input_issue(elem, model) {
                    return Err(reason);
                }
                let steel_f = elem_steel
                    .then(|| sepika_design_jp::material_strength::section_steel_f(sec, Some(mat)))
                    .transpose()
                    .map_err(|reason| format!("部材 {:?}・断面 {:?}: {reason}", elem.id, sec.id))?;
                let rank = if bond_failures.contains(&elem.id)
                    || failure_step == Some(ds_step)
                        && po
                            .rc_wall_shear
                            .as_ref()
                            .is_some_and(|history| history.brittle_members.contains(&elem.id))
                {
                    MemberRank::FD
                } else if is_brace_elem && elem_steel {
                    let len = model.member_length(elem);
                    let i_min = sec.iy.min(sec.iz);
                    if sec.area <= 0.0 || i_min <= 0.0 || len <= 0.0 {
                        return Ok(());
                    }
                    let radius = (i_min / sec.area).sqrt();
                    if radius <= 0.0 {
                        return Ok(());
                    }
                    let f_value = steel_f.expect("鋼部材の基準強度を解決済み");
                    steel_brace_type(len / radius, f_value)
                } else if elem_steel {
                    let Some(shape) = sec.shape.as_ref() else {
                        return Ok(());
                    };
                    let member_use = steel_member_use_of(elem, model);
                    let Some(rank) = steel_width_thickness_rank(shape, member_use, &mat.name)
                    else {
                        return Ok(());
                    };
                    rank
                } else if let Some(SectionShape::RcWall { thickness, .. }) = sec.shape.as_ref() {
                    if mat.category != sepika_core::model::MaterialCategory::Concrete {
                        return Err(format!("壁要素 {:?}: RC材料を確認できません", elem.id));
                    }
                    let fc = mat
                        .fc
                        .filter(|v| v.is_finite() && *v > 0.0)
                        .ok_or_else(|| {
                            format!("壁要素 {:?}: Fc が未設定または不正です", elem.id)
                        })?;
                    let wall = po
                        .wall_response_at(elem.id, ds_step)
                        .map_err(|reason| reason.description().to_string())?;
                    let wgeom =
                        sepika_element::wall::wall_element::wall_element_geometry(elem, model)
                            .ok_or_else(|| format!("壁要素 {:?}: 壁幾何が不正です", elem.id))?;
                    let geometry = rc_wall_ds_geometry(elem, model, wall_index.plate_of(elem.id))
                        .map_err(|reason| format!("壁要素 {:?}: {reason}", elem.id))?;
                    let brittle =
                        rc_wall_failure.is_some_and(|failure| failure.walls.contains(&elem.id));
                    let (shear_n, ultimate_n) =
                        match po.validated_rc_wall_shear_at(model, elem.id, ds_step)? {
                            Some(check) if brittle || check.shear_n.abs() < check.ultimate_n => {
                                (check.shear_n, Some(check.ultimate_n))
                            }
                            Some(_) => {
                                return Err(format!(
                                    "壁 ID {}: 壁脚せん断終局照査と破壊時点が不整合です",
                                    elem.id.0
                                ))
                            }
                            None => (0.0, None),
                        };
                    let Some(tau_over_fc) = rc_wall_tau_over_fc(shear_n, *thickness, wgeom.lw, fc)
                    else {
                        return Err(format!("壁要素 {:?}: τu/Fc の入力が不正です", elem.id));
                    };
                    let eligible = geometry.columns.map(|(_, area, diameter)| {
                        sepika_design_jp::secondary::ds_group::rc_wall_side_column_eligible(
                            geometry.clear_length_mm,
                            geometry.clear_height_mm,
                            *thickness,
                            area,
                            diameter,
                        )
                        .ok_or_else(|| {
                            format!("壁要素 {:?}: 側柱寸法条件の入力が不正です", elem.id)
                        })
                    });
                    let [left, right] = eligible;
                    let eligible = [left?, right?];
                    let wall_structure = self.core.wall_structure || eligible.contains(&false);
                    let ultimate = ultimate_n
                        .map_or_else(|| "—（壁脚Q=0）".into(), |value| format!("{value:.3} N"));
                    output.wall_details.push(format!(
                        "壁 ID {} / 壁版 ID {}: Q_Ds={:.3} N, Q_壁脚={:.3} N, Qwsu={ultimate}, {}, t={:.3} mm, l_cc={:.3} mm, Fc={:.3} N/mm², τu/Fc={:.9}; 内法 {:.3}×{:.3} mm; 側柱 ID {} (Ac={:.3} mm², 最小径={:.3} mm): {} / ID {} (Ac={:.3} mm², 最小径={:.3} mm): {}; 適用表: {}。2015年版引用（日本建築防災協会 2024年3月報告書 本文44頁）",
                        elem.id.0, geometry.plate.0, wall.qw_n, shear_n,
                        if brittle { "せん断破壊" } else { "せん断終局未到達" },
                        thickness, wgeom.lw, fc, tau_over_fc,
                        geometry.clear_length_mm, geometry.clear_height_mm,
                        geometry.columns[0].0.0, geometry.columns[0].1, geometry.columns[0].2,
                        if eligible[0] { "適格" } else { "寸法不足" },
                        geometry.columns[1].0.0, geometry.columns[1].1, geometry.columns[1].2,
                        if eligible[1] { "適格" } else { "寸法不足" },
                        if wall_structure { "壁式構造用" } else { "通常" },
                    ));
                    rc_wall_type(tau_over_fc, wall_structure, brittle)
                } else if let Some(SectionShape::RcBeamRect { b, d, rebar }) = sec.shape.as_ref() {
                    if sepika_design_jp::MemberKind::of_element(elem, model)
                        != sepika_design_jp::MemberKind::Girder
                    {
                        return Err(format!(
                            "部材 {:?}・断面 {:?}: 新型RC梁断面の用途が梁ではありません",
                            elem.id, sec.id
                        ));
                    }
                    let Some(resp) = resp_by_elem.get(&elem.id) else {
                        return Err(format!(
                            "部材 {:?}・断面 {:?}: 増分解析応答がありません",
                            elem.id, sec.id
                        ));
                    };
                    let clear_span = rc_rank_clear_span(model, elem, sec)?;
                    rank_new_rc_beam(
                        elem.id, sec.id, *b, *d, rebar, mat, rebar_mat, shear_mat, resp, clear_span,
                    )?
                } else if matches!(
                    sec.shape,
                    Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
                ) {
                    column_ds.candidates.get(&elem.id).copied().ok_or_else(|| {
                        let missing = output.column_unavailable.join("\n");
                        format!("柱 ID {}の自動部材種別を保留します。\n{missing}", elem.id.0)
                    })?
                } else {
                    return Ok(());
                };
                per_story[idx].push(rank);
                computed.insert(elem.id);
                if above_ground_indices.contains(&idx) {
                    member_ranks.push((elem.id, rank));
                }

                let Some(group) = group else {
                    return Ok(());
                };
                let capacity_n = capacities_by_member
                    .get(&elem.id)
                    .copied()
                    .flatten()
                    .ok_or_else(|| {
                        format!(
                            "部材 {:?}: 群判定用の耐力入力がありません。負担力では代用できません",
                            elem.id
                        )
                    })?;
                let gi = rank_index_for_group(rank);
                if matches!(group, ForceGroup::Wall | ForceGroup::Brace) {
                    wall_members[idx].push((gi, capacity_n));
                } else {
                    cb_members[idx].push((gi, capacity_n));
                }
                Ok(())
            };
            for (elem, idx, group) in rank_members {
                if let Err(reason) = classify(elem, idx, group) {
                    rank_errors[idx].get_or_insert(reason);
                }
            }
            for cut in &ds_response.cuts {
                if let Some(force) = cut
                    .forces
                    .iter()
                    .find(|force| !computed.contains(&force.elem))
                {
                    rank_errors[cut.layer].get_or_insert_with(|| {
                        format!(
                            "部材 {:?}: 自動部材ランクの確定評価データが不足しています",
                            force.elem
                        )
                    });
                }
            }
        }
        let story_rank = |i: usize| -> Result<MemberRank, String> {
            if let Some(reason) = &rank_errors[i] {
                return Err(reason.clone());
            }
            if self.core.design_rank_auto {
                worst_rank(&per_story[i])
                    .ok_or_else(|| "自動部材ランクの確定評価データが不足しています".to_string())
            } else if manual_fd[i] {
                Ok(MemberRank::FD)
            } else {
                Ok(self.core.design_rank)
            }
        };
        let story_ds = |i: usize, rep_rank: MemberRank| -> Result<f64, String> {
            let force = layer_forces[i].as_ref().map_err(Clone::clone)?;
            let beta_u = force.beta_u;
            let pure_noncollapsed = include_noncollapsed
                && !above_ground_indices.contains(&i)
                && ds_response.cuts[i]
                    .forces
                    .iter()
                    .all(|f| f.group == ForceGroup::Frame);
            if matches!(
                self.core.design_frame,
                sepika_design_jp::secondary::holding_capacity::FrameType::RcWall
                    | sepika_design_jp::secondary::holding_capacity::FrameType::SteelBrace
            ) && force.wall_n == 0.0
                && force.brace_n == 0.0
                && !pure_noncollapsed
            {
                return Err("宣言した壁・筋かい架構の負担力がありません。架構・方向・評価点を確認してください".into());
            }
            let explicit_group = |rank: MemberRank| match rank {
                MemberRank::FA => GroupType::A,
                MemberRank::FB => GroupType::B,
                MemberRank::FC => GroupType::C,
                MemberRank::FD => GroupType::D,
            };
            let cb_group = if self.core.design_rank_auto {
                member_group(&cb_members[i]).ok_or_else(|| {
                        if ds_response.cuts[i].forces.iter().any(|force| {
                            force.group == ForceGroup::Frame
                                && evaluation_model.element(force.elem).is_some_and(|elem| {
                                    holding_group_for_member(evaluation_model, elem, Some(force.group))
                                        == Some(ForceGroup::Frame)
                                })
                        }) {
                            format!("層{}: 存在する柱梁群の耐力入力が欠損しています", i+1)
                        } else {
                            format!("層{}: 柱梁群を持たない構造の自動Ds判定は未対応です。明示設計入力が必要です", i+1)
                        }
                    })?
            } else {
                explicit_group(rep_rank)
            };
            if beta_u == 0.0 {
                let rank = match cb_group {
                    GroupType::A => MemberRank::FA,
                    GroupType::B => MemberRank::FB,
                    GroupType::C => MemberRank::FC,
                    GroupType::D => MemberRank::FD,
                };
                let frame = if is_rc_frame {
                    sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame
                } else {
                    sepika_design_jp::secondary::holding_capacity::FrameType::SteelFrame
                };
                return Ok(sepika_design_jp::secondary::holding_capacity::ds_value(
                    frame, rank,
                ));
            }
            let wall_group = if self.core.design_rank_auto {
                member_group(&wall_members[i])
                    .ok_or_else(|| format!("層{}: 壁・筋かい群の耐力入力が欠損しています", i + 1))?
            } else if rc_wall_failure.is_some_and(|failure| failure.layers.contains(&i)) {
                GroupType::D
            } else {
                explicit_group(rep_rank)
            };
            if is_rc_frame {
                Ok(ds_rc(wall_group, beta_u, cb_group))
            } else {
                Ok(ds_steel(wall_group, beta_u, cb_group))
            }
        };

        if include_noncollapsed {
            for layer in layers.iter().filter(|layer| {
                crate::summary::is_above_ground(layer)
                    && !above_ground_indices.contains(&layer.index)
            }) {
                let i = layer.index;
                let design = story_rank(i).and_then(|rank| {
                    if !bond_pending[i].is_empty() {
                        return Err(bond_pending[i].join("\n"));
                    }
                    let ds = story_ds(i, rank)?;
                    let force = layer_forces[i].as_ref().map_err(Clone::clone)?;
                    let qun_n = metrics[i].fes.clone().and_then(|fes| {
                        sepika_design_jp::secondary::holding_capacity::required_capacity_n(
                            ds, fes, qud[i],
                        )
                    });
                    Ok(StoryDsDemand {
                        beta_u: force.beta_u,
                        ds,
                        qun_n,
                    })
                });
                output.noncollapsed.push(NoncollapsedStoryDs {
                    layer: i,
                    step: ds_step,
                    direction: view_dir,
                    sign,
                    run_id: ds_point.run_id.clone(),
                    design,
                });
            }
        }

        let collect_design_values =
            |value: fn(&crate::summary::StoryMetric) -> &Result<f64, String>| {
                above_ground
                    .iter()
                    .map(|layer| value(&metrics[layer.index]).clone())
                    .collect::<Result<Vec<_>, _>>()
            };
        let fes = collect_design_values(|metric| &metric.fes)?;
        let rs = collect_design_values(|metric| &metric.rs)?;
        let re = collect_design_values(|metric| &metric.re)?;
        let ds_forces = above_ground_indices
            .iter()
            .map(|&i| layer_forces[i].clone())
            .collect::<Result<Vec<_>, _>>()?;
        let capacity_forces = capacity_po.evaluate_stories_in_layers(
            capacity_point,
            EvaluationPurpose::HoldingCapacity,
            &above_ground_indices,
        )?;
        let mut story_ranks = Vec::new();
        let mut ds_vec = Vec::new();
        for (pos, &i) in above_ground_indices.iter().enumerate() {
            let candidate = story_rank(i).and_then(|rank| Ok((rank, story_ds(i, rank)?)));
            let (rank, ds) = match candidate {
                Ok(pair) => pair,
                Err(reason) if qu_holds.is_empty() => return Err(reason),
                Err(reason) => {
                    qu_holds.push(reason);
                    continue;
                }
            };
            if !bond_pending[i].is_empty() {
                continue;
            }
            story_ranks.push(rank);
            ds_vec.push(ds);
            if capacity_po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
            {
                let qu_n = capacity_forces[pos].qu_n.abs();
                let qun_n = sepika_design_jp::secondary::holding_capacity::required_capacity_n(
                    ds, fes[pos], qud[i],
                )?;
                if qu_n < qun_n {
                    output.shortfalls.push(format!(
                        "{view_dir:?}{} 層{} 許容変形量で耐力不足（Qu評価step {}、Qu={:.3} kN、Qun={:.3} kN、不足量={:.3} kN、Ds候補による比較）",
                        sign.label(), i + 1, capacity_point.step, qu_n / 1000.0, qun_n / 1000.0, (qun_n - qu_n) / 1000.0
                    ));
                }
            }
        }
        if !qu_holds.is_empty() {
            qu_holds.extend(self.holding_reasons(&output.column_unavailable));
            return Err(qu_holds.join("\n"));
        }
        output.beta_u = ds_forces.iter().map(|force| force.beta_u).collect();
        let heights: Vec<_> = above_ground.iter().map(|layer| layer.height).collect();
        let qu_n: Vec<_> = capacity_forces.iter().map(|force| force.qu_n).collect();
        let above_ground_values =
            |values: &[f64]| -> Vec<f64> { above_ground.iter().map(|l| values[l.index]).collect() };
        let mut result = check_holding_capacity_at_state(
            &qu_n,
            &above_ground_values(&capacity_curve.story_drift),
            &above_ground_values(&qud),
            &ds_vec,
            &fes,
            &rs,
            &re,
            &heights,
            member_ranks,
        )?;
        for (story, layer) in result.stories.iter_mut().zip(&above_ground) {
            story.story = layer.top;
        }
        output.source = Some(HoldingCapacitySource {
            direction: view_dir,
            qu_steps: vec![Some(capacity_point.step); above_ground.len()],
            response_step: Some(ds_step),
            ds_point: ds_point.clone(),
            capacity_point: capacity_point.clone(),
            ds_forces,
            rc_wall_failure_layers: rc_wall_failure
                .map_or_else(Vec::new, |failure| failure.layers.clone()),
            other_collapse: earlier_other_collapse.cloned(),
            capacity_forces,
            termination: po.termination.clone(),
            capacity_termination: capacity_po.termination.clone(),
            ds_mechanism: mechanism,
            ds_conditions,
            capacity_conditions,
        });
        Ok((result, story_ranks))
    }
}

fn rc_rank_clear_span(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    section: &sepika_core::model::Section,
) -> Result<f64, String> {
    sepika_design_jp::rc::rc_member_clear_span(elem, model).map_err(|reason| {
        format!(
            "部材 ID {}・断面 {}（ID {}）: {reason}。自動部材種別・Ds・必要保有水平耐力・合否を保留します",
            elem.id.0, section.name, section.id.0,
        )
    })
}

#[allow(clippy::too_many_arguments)]
fn rank_new_rc_beam(
    elem_id: ElemId,
    section_id: sepika_core::ids::SectionId,
    b: f64,
    d: f64,
    rebar: &sepika_core::section_shape::RcBeamRebar,
    mat: &sepika_core::model::Material,
    rebar_mat: Option<&sepika_core::model::Material>,
    shear_mat: Option<&sepika_core::model::Material>,
    response: &sepika_solver::nonlinear::pushover::PushoverMemberResponse,
    clear_span: f64,
) -> Result<sepika_design_jp::secondary::holding_capacity::MemberRank, String> {
    let error = |message: &str| format!("部材 {:?}・断面 {:?}: {}", elem_id, section_id, message);
    rebar
        .validate(b, d)
        .map_err(|_| error("配筋形状が不正です"))?;
    let fc = mat
        .fc
        .filter(|fc| *fc > 0.0)
        .ok_or_else(|| error("Fc が未設定または 0 以下です"))?;
    if clear_span <= 0.0 {
        return Err(error("内法スパンが 0 以下です"));
    }
    let sigma_y = sepika_core::material_grade::rebar_yield_strength(rebar_mat)
        .or(mat.fy)
        .ok_or_else(|| error("主筋の降伏強度を解決できません"))?;
    let sigma_wy = sepika_core::material_grade::shear_rebar_yield_strength(shear_mat)
        .ok_or_else(|| error("せん断補強筋の降伏強度を解決できません"))?;
    if rebar.is_unset() {
        return Err(error("配筋が未設定です"));
    }
    let pw = rebar.pw(b);
    let (top_rank, _, _) = rank_new_rc_beam_side(
        b,
        d,
        rebar,
        true,
        sigma_y,
        fc,
        pw,
        sigma_wy,
        clear_span,
        response.axial,
        response.shear_strong.abs(),
    );
    let (bottom_rank, _, _) = rank_new_rc_beam_side(
        b,
        d,
        rebar,
        false,
        sigma_y,
        fc,
        pw,
        sigma_wy,
        clear_span,
        response.axial,
        response.shear_strong.abs(),
    );
    Ok(worst_rc_beam_rank(top_rank, bottom_rank))
}

fn worst_rc_beam_rank(
    top: sepika_design_jp::secondary::holding_capacity::MemberRank,
    bottom: sepika_design_jp::secondary::holding_capacity::MemberRank,
) -> sepika_design_jp::secondary::holding_capacity::MemberRank {
    sepika_design_jp::secondary::member_rank::worst_rank(&[top, bottom])
        .expect("上下側のランクは空ではありません")
}

#[allow(clippy::too_many_arguments)]
fn rank_new_rc_beam_side(
    b: f64,
    d: f64,
    rebar: &sepika_core::section_shape::RcBeamRebar,
    tension_is_top: bool,
    sigma_y: f64,
    fc: f64,
    pw: f64,
    sigma_wy: f64,
    clear_span: f64,
    axial: f64,
    shear: f64,
) -> (
    sepika_design_jp::secondary::holding_capacity::MemberRank,
    f64,
    f64,
) {
    use sepika_core::rc_capacity::{rc_qmu_simple, rc_qsu_simple, RcCapacityInput};
    use sepika_design_jp::secondary::ds_group::rc_beam_type;

    let bending = rebar.bending_steel(d, tension_is_top);
    let input = RcCapacityInput {
        b,
        d,
        at: bending.tension.area_mm2,
        d_eff: bending.tension.effective_depth_mm,
        sigma_y,
        fc,
        pw,
        sigma_wy,
        clear_span,
        sigma_0: axial / (b * d),
    };
    let qmu = rc_qmu_simple(&input);
    let qsu = rc_qsu_simple(&input);
    let tau_over_fc = (shear / (b * d)) / fc;
    let brittle = qmu > 0.0 && qsu < qmu;
    (rc_beam_type(tau_over_fc, brittle), qmu, qsu)
}

#[cfg(test)]
#[path = "../../../../tests/support/holding_clear_span.rs"]
mod holding_clear_span;
#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::holding_column_rank::give_wall_candidate_fixture_independent_column_ranks;
    use sepika_core::model::Material;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};
    use sepika_design_jp::secondary::holding_capacity::MemberRank;

    #[test]
    fn orthogonal_rc_wall_rank_does_not_change_the_column_and_beam_group() {
        use sepika_design_jp::secondary::ds_group::{
            ds_rc, member_group, rank_index_for_group, GroupType,
        };
        use MemberRank::{FA, FD};

        let model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        let wall = model.element(ElemId(4)).unwrap();
        let capacities = [
            (ElemId(0), FA, 400_000.0),
            (ElemId(2), FA, 500_000.0),
            (wall.id, FD, 900_000.0),
        ];
        let frame: Vec<_> = capacities
            .into_iter()
            .filter(|(id, _, _)| {
                holding_group_for_member(
                    &model,
                    model.element(*id).unwrap(),
                    Some(ForceGroup::Frame),
                ) == Some(ForceGroup::Frame)
            })
            .map(|(_, rank, capacity)| (rank_index_for_group(rank), capacity))
            .collect();

        assert_eq!(frame.len(), 2);
        let group = member_group(&frame).unwrap();
        assert_eq!(group, GroupType::A);
        assert_eq!(ds_rc(GroupType::D, 0.0, group), 0.3);
        assert_eq!(
            holding_group_for_member(&model, wall, Some(ForceGroup::Wall)),
            Some(ForceGroup::Wall)
        );
    }

    #[test]
    fn rc_bond_holds_both_rank_modes_without_changing_the_capacity_step() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        for (id, circular) in [(ElemId(2), false), (ElemId(0), false), (ElemId(0), true)] {
            let mut app = rc_rank_portal(expanded_model(), circular, 3000.0);
            let step = app
                .displayed_pushover()
                .unwrap()
                .capacity_evaluation
                .as_ref()
                .unwrap()
                .step;
            let reason = app.compute_holding_capacity().err().unwrap();
            assert!(
                reason.contains("付着未確認") && reason.contains("部材種別・Ds・Qunの採用保留"),
                "{reason}"
            );
            app.confirm_test_rc_bonds();
            app.compute_unconfirmed_holding_capacity().unwrap();
            app.fail_test_rc_bond(id);
            app.core.ultimate_include_bond = false;
            for auto in [false, true] {
                app.core.design_rank_auto = auto;
                let (result, details) = app.compute_holding_capacity_with_wall_failure();
                let reason = result.err().unwrap();
                assert!(
                    reason.contains(&format!("RC部材 ID {}", id.0))
                        && reason.contains("付着不適合・設計上FD")
                        && reason.contains("Quの採用保留"),
                    "{reason}"
                );
                assert!(app.core.scoped.holding_capacity_source.is_none());
                assert!(details.is_empty());
                assert_eq!(
                    app.displayed_pushover()
                        .unwrap()
                        .capacity_evaluation
                        .as_ref()
                        .unwrap()
                        .step,
                    step
                );
            }
        }
    }

    #[test]
    fn column_bond_needs_both_axes_and_both_points_and_ng_overrides_omission() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use crate::app::result_validity::{RcColumnHinges::*, RcColumnLocalDirection::*};
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::{
            Ds, HoldingCapacity,
        };
        let mut model = expanded_model();
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
            unreachable!()
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        rebar.x = vec![2];
        rebar.y = vec![2];
        let mut app = rc_rank_portal(model, false, 3000.0);
        let column = ElemId(0);
        let adoption = |app: &App| {
            app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign)
                .for_member(column)
        };
        for purpose in [Ds, HoldingCapacity] {
            app.adopt_holding_evaluation(purpose).unwrap();
            for axis in [Y, Z] {
                assert!(matches!(adoption(&app), RcBondAdoption::Pending(_)));
                app.core
                    .scoped
                    .results
                    .as_mut()
                    .unwrap()
                    .holding_evaluations
                    .last_mut()
                    .unwrap()
                    .test_column_bond_layers(column, axis, OneEndWithOtherElastic, 100.0);
            }
        }
        assert_eq!(
            adoption(&app),
            RcBondAdoption::Confirmed,
            "{:?}",
            app.rc_column_holding_report()
        );
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[1]
            .test_column_bond_layers(column, Z, BothEnds, 10.0);
        assert!(
            matches!(adoption(&app), RcBondAdoption::Failed(_)),
            "{:?}",
            app.rc_column_holding_report()
        );
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("付着不適合・設計上FD")
                && reason.contains("付着応力度が付着割裂強度を超えています"),
            "{reason}"
        );
        assert!(app
            .rc_column_holding_report()
            .iter()
            .any(|s| s.contains("Ds部材種別") && s.contains("柱 ID 0") && s.contains("設計上FD")));
    }

    #[test]
    fn bond_hold_preserves_target_shortfalls_on_independent_and_fd_stories() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_core::ids::{NodeId, StoryId};
        use sepika_core::model::Constraint;
        let mut model = rc_rank_portal(expanded_model(), false, 3000.0).core.model;
        let mut roof = model.stories[1].clone();
        roof.id = StoryId(2);
        roof.name = "3F".into();
        roof.elevation = Some(6000.0);
        roof.node_ids.clear();
        for source in [2, 3, 4] {
            let mut node = model.nodes[source].clone();
            node.id = NodeId(model.nodes.len() as u32);
            node.story = Some(roof.id);
            node.coord[2] = 6000.0;
            if source != 4 {
                roof.node_ids.push(node.id);
            }
            model.nodes.push(node);
        }
        model.constraints.push(Constraint::rigid_diaphragm(
            roof.id,
            model.nodes.last().unwrap().id,
            roof.node_ids.clone(),
        ));
        let shift = roof.node_ids[0].0 - 2;
        model.stories.push(roof);
        for source in [0, 1, 2] {
            let mut member = model.elements[source].clone();
            member.id = ElemId(model.elements.len() as u32);
            for node in &mut member.nodes {
                node.0 += if node.0 < 2 { 2 } else { shift };
            }
            model.elements.push(member);
        }
        let mut app = App::default();
        app.load_model(model);
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame;
        app.core.analysis_cfg.push_apply_long_term = true;
        app.core.analysis_cfg.push_use_drift_angle = false;
        app.core.analysis_cfg.threads = 1;
        app.run_preparation();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_seismic(SeismicDir::X);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_seismic(SeismicDir::Y);
        app.core.analysis_cfg.push_use_max_disp = true;
        app.core.analysis_cfg.push_max_disp = 0.5;
        app.core.analysis_cfg.push_steps = 5;
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        crate::app::tests::select_holding_points(&mut app);
        app.confirm_test_rc_bonds();
        app.core.scoped.rc_bond_records.remove(&ElemId(2));
        for auto in [true, false] {
            app.core.design_rank_auto = auto;
            let reason = app.compute_holding_capacity().err().unwrap();
            assert!(reason.contains("付着未確認"), "{reason}");
            for text in [reason, crate::summary::build_report_csv(&app)] {
                assert!(!text.contains("層1 許容変形量で耐力不足"));
                assert!(text.contains("層2 許容変形量で耐力不足"), "{text}");
            }
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
        app.fail_test_rc_bond(ElemId(2));
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("設計上FD") && reason.contains("Quの採用保留"),
            "{reason}"
        );
        for text in [reason, crate::summary::build_report_csv(&app)] {
            assert!(text.contains("層1 許容変形量で耐力不足"));
            assert!(text.contains("層2 許容変形量で耐力不足"));
        }
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn noncollapsed_bond_holds_only_its_story_and_forces_fd_on_failure() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.confirm_test_rc_bonds();
        let column = ElemId(8);
        app.core.scoped.rc_bond_records.remove(&column);
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert!(
            rows[0].design.as_ref().unwrap_err().contains("付着未確認"),
            "{rows:?}"
        );
        assert_eq!(rows[1].design.as_ref().unwrap().ds, 0.30);
        app.fail_test_rc_bond(column);
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows[0].design.as_ref().unwrap().ds, 0.45);
        assert_eq!(rows[1].design.as_ref().unwrap().ds, 0.30);
    }

    #[test]
    fn rc_rank_candidates_use_both_confirmed_faces() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use MemberRank::{FA, FB, FD};

        // 柱は両端各 300 mm の控除で内法 1350 mm となり、内法高さ比 2.25 で FB。
        // 梁の内法 300 mm では Qmu 約 1.70 MN が Qsu 約 0.82 MN を上回り FD。
        for (target, circular, height_mm, width_mm, expected) in [
            (ElemId(0), false, 3000.0, 4000.0, FA),
            (ElemId(0), false, 1950.0, 4000.0, FB),
            (ElemId(0), true, 3000.0, 4000.0, FA),
            (ElemId(0), true, 1950.0, 4000.0, FB),
            (ElemId(2), false, 3000.0, 4000.0, FA),
            (ElemId(2), false, 3000.0, 900.0, FD),
        ] {
            let mut model = expanded_model();
            model.nodes[1].coord[0] = width_mm;
            model.nodes[3].coord[0] = width_mm;
            let mut app = rc_rank_portal(model, circular, height_mm);
            let po = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let step = po.ds_evaluation.as_ref().unwrap().step;
            let response = po
                .confirmed_history
                .as_mut()
                .unwrap()
                .iter_mut()
                .find(|record| record.step == step)
                .unwrap()
                .members
                .iter_mut()
                .find(|member| member.elem == target)
                .unwrap();
            response.axial = 0.0;
            response.shear_strong = 0.0;
            response.shear_weak = 0.0;
            app.confirm_test_rc_bonds();
            let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
            assert!(
                candidate.member_ranks.contains(&(target, expected)),
                "{:?}",
                candidate.member_ranks
            );
        }
    }

    #[test]
    fn rc_rank_ignores_a_foundation_beam() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let mut members: Vec<_> = candidate.member_ranks.iter().map(|(id, _)| *id).collect();
        members.sort_unstable();
        assert_eq!(members, [ElemId(0), ElemId(1), ElemId(2)]);
        let error = app.compute_holding_capacity().err().expect("保留");
        assert!(
            error.contains("全体・部分・局部崩壊形は採用保留"),
            "{error}"
        );
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn rc_joint_ds_alpha_and_unavailable_reason_follow_only_the_adopted_run() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        assert!(app.rc_joint_ds_report().is_empty());
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let ds = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::Ds)
            .unwrap();
        assert_eq!(ds.rc_joint_alpha, 1.1);
        ds.rc_joint_alpha = 1.25;
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let (mut restored, path) = crate::app::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION),
            Some(DESIGN_CONTRACT_VERSION),
            "rc-joint-ds-alpha",
        );
        std::fs::remove_file(path).unwrap();
        let lines = restored.rc_joint_ds_report();
        assert!(!lines.is_empty());
        assert!(
            lines
                .iter()
                .all(|line| line.contains("α=1.25 未算定") && line.contains("十字形")),
            "{lines:?}"
        );
        assert!(crate::summary::build_report_csv(&restored).contains("α=1.25 未算定"));
        restored.core.model.nodes[0].coord[0] += 1.0;
        assert!(restored.rc_joint_ds_report().is_empty());
    }

    #[test]
    fn rc_column_ds_details_are_available_without_a_holding_capacity_point() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        bundle.pushover_x.as_mut().unwrap().capacity_evaluation = None;
        let error = app
            .compute_holding_capacity()
            .err()
            .expect("保有耐力比較の保留");
        assert!(error.contains("保有耐力比較用の評価点"), "{error}");
        assert!(
            app.core.scoped.ds_column_details.iter().any(|line| {
                line.contains("Ds部材種別") && line.contains("柱 ID 0") && line.contains("確定保留")
            }),
            "{:?}",
            app.core.scoped.ds_column_details
        );
        assert!(app
            .core
            .scoped
            .ds_column_details
            .iter()
            .all(|line| { !line.contains("保有水平耐力の保証設計") }));
    }

    #[test]
    fn rc_column_ds_retains_endpoint_axial_fd_when_beam_face_forces_are_missing() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        use sepika_solver::nonlinear::pushover::RcColumnForceIssue;

        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let adoption = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::Ds)
            .unwrap();
        let target = ElemId(0);
        let record = adoption
            .run
            .confirmed_history
            .as_mut()
            .unwrap()
            .iter_mut()
            .find(|record| record.step == adoption.point.step)
            .unwrap();
        let response = record
            .members
            .iter_mut()
            .find(|member| member.elem == target)
            .unwrap();
        response.axial = 0.0;
        response.rc_column_table_compression_n = Some(20_000_000.0);
        response.rc_column_table_shear_n = Some([None, None]);
        response.rc_column_actions = None;
        response.rc_column_force_issue = Some(RcColumnForceIssue::PointLoadSideUnconfirmed);
        record
            .rc_column_force_profiles
            .retain(|(elem, _)| *elem != target);

        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        assert!(candidate.member_ranks.contains(&(target, MemberRank::FD)));
        assert!(
            app.core.scoped.ds_column_details.iter().any(|line| {
                line.contains("柱 ID 0")
                    && line.contains("FD、σ0/Fc=")
                    && line.contains("τu/Fc=未算定")
                    && line.contains("集中部材荷重の内外を回復精度内で特定できない")
            }),
            "{:?}",
            app.core.scoped.ds_column_details
        );
    }

    #[test]
    fn rc_column_variable_shear_holds_rank_but_uses_adopted_section_forces_for_guarantee() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use crate::app::result_validity::RcColumnLocalDirection;
        use sepika_core::model::{MemberLoad, MemberLoadKind};
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        use sepika_solver::statics::analysis::SeismicDir;

        let mut model = expanded_model();
        let Some(SectionShape::RcColumnRect { rebar, .. }) = model.sections[0].shape.as_mut()
        else {
            panic!("矩形RC柱が必要");
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        let target = ElemId(0);
        model.load_cases[0].member.push(MemberLoad::manual(
            target,
            [1.0, 0.0, 0.0],
            MemberLoadKind::Distributed {
                a: 200.0,
                b: 2_600.0,
                w1: -1.0,
                w2: 2.0,
            },
        ));
        let mut app = rc_rank_portal(model, false, 3000.0);
        let purposes = [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity];
        for purpose in purposes {
            app.adopt_holding_evaluation(purpose).unwrap();
        }
        for input in &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
        {
            assert!(input
                .run
                .confirmed_history
                .as_ref()
                .unwrap()
                .iter()
                .any(|record| record.step == 0));
            for direction in [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z] {
                input.test_confirm_through_main_bars(target, direction);
            }
        }
        let report = app.rc_column_holding_report();
        assert!(
            report.iter().any(|row| row.contains("Ds部材種別")
                && row.contains("柱 ID 0")
                && row.contains("τu/Fc=未算定")
                && row.contains("QD=")
                && row.contains("QG=")),
            "{report:?}"
        );
        assert!(
            report
                .iter()
                .any(|row| row.contains("保有水平耐力の保証設計")
                    && row.contains("柱 ID 0")
                    && row.contains("QD=")
                    && row.contains("実材軸i端から")
                    && row.contains("ΔQ=")
                    && row.contains("実せん断の支配断面")
                    && row.contains("|Q|=")),
            "{report:?}"
        );

        app.core.analysis_cfg.push_dir = SeismicDir::Y;
        app.run_pushover();
        let y = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_y
            .as_mut()
            .unwrap();
        y.ds_evaluation = Some(
            y.evaluation_point(
                EvaluationPurpose::Ds,
                SeismicDir::Y,
                y.capacity_curve.last().unwrap().step,
                "Y方向の採用点".into(),
            )
            .unwrap(),
        );
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let csv = crate::summary::build_report_csv(&app);
        let adopted = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations;
        for direction in [SeismicDir::X, SeismicDir::Y] {
            let point = &adopted
                .iter()
                .find(|input| {
                    input.point.direction == direction
                        && input.point.purpose == EvaluationPurpose::Ds
                })
                .unwrap()
                .point;
            assert!(
                csv.contains(&format!(
                    "全体{direction:?}方向 run ID {} Ds部材種別",
                    point.run_id
                )),
                "{csv}"
            );
        }
    }

    fn single_wall_619_model(clear_height_mm: f64) -> sepika_core::model::Model {
        use sepika_core::section_shape::SectionShape;
        let mut model = crate::app::rc_wall_side_column_tests::fixture::input_model();
        for node in &mut model.nodes {
            if node.coord[0] == 4000.0 {
                node.coord[0] = 3000.0;
            }
            if node.coord[2] == 3000.0 {
                node.coord[2] = clear_height_mm + 400.0;
            }
        }
        model.stories[1].elevation = Some(clear_height_mm + 400.0);
        let column_rebar = match model.sections[0].shape.clone().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => rebar,
            _ => unreachable!(),
        };
        let shapes = [
            SectionShape::RcColumnRect {
                b: 400.0,
                d: 400.0,
                rebar: column_rebar,
            },
            SectionShape::RcBeamRect {
                b: 400.0,
                d: 400.0,
                rebar: RcBeamRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    top: vec![4],
                    bottom: vec![4],
                    cover: 40.0,
                    stirrup: BeamStirrup {
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                        legs: 2,
                    },
                },
            },
            SectionShape::RcWall {
                thickness: 200.0,
                ps: 0.002,
                pwh_ratio: Some(0.004),
                pwv_ratio: Some(0.002),
            },
        ];
        for (section, shape) in model.sections.iter_mut().zip(shapes) {
            let old = section.clone();
            *section = shape.to_section(old.id, old.name);
            section.frame_use = old.frame_use;
            section.material = old.material;
            section.rebar_material = old.rebar_material;
            section.shear_rebar_material = old.shear_rebar_material;
        }
        model
    }

    fn wall_619_geometry(model: &sepika_core::model::Model) -> Result<RcWallDsGeometry, String> {
        let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(model);
        let id = index.generated_elem_ids().next().unwrap();
        rc_wall_ds_geometry(expanded.element(id).unwrap(), &expanded, index.plate_of(id))
    }

    #[test]
    fn rc_wall_619_real_support_faces_and_side_columns_select_table_without_changing_stress() {
        use sepika_design_jp::secondary::ds_group::{
            rc_wall_side_column_eligible, rc_wall_tau_over_fc, rc_wall_type,
        };
        for (height, eligible, rank) in [
            (1500.0, true, MemberRank::FB),
            (1600.0, true, MemberRank::FB),
            (2400.0, false, MemberRank::FD),
        ] {
            let model = single_wall_619_model(height);
            let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
            let id = index.generated_elem_ids().next().unwrap();
            let wall = expanded.element(id).unwrap();
            let center = sepika_core::model::wall_element_geometry(wall, &expanded)
                .unwrap()
                .lw;
            let geometry = rc_wall_ds_geometry(wall, &expanded, index.plate_of(id)).unwrap();
            assert_eq!(center, 3000.0);
            assert_eq!(
                (geometry.clear_length_mm, geometry.clear_height_mm),
                (2600.0, height)
            );
            assert_eq!(
                geometry.columns,
                [(ElemId(0), 160000.0, 400.0), (ElemId(1), 160000.0, 400.0)]
            );
            let eligibility = geometry.columns.map(|(_, area, diameter)| {
                rc_wall_side_column_eligible(2600.0, height, 200.0, area, diameter).unwrap()
            });
            assert_eq!(eligibility, [eligible; 2]);
            let ratio = rc_wall_tau_over_fc(3e6, 200.0, center, 24.0).unwrap();
            assert_eq!(ratio, 5.0 / 24.0);
            assert_eq!(
                rc_wall_type(ratio, eligibility.contains(&false), false),
                rank
            );
        }
        let mut model = single_wall_619_model(1500.0);
        let mut small = model.sections[0].clone();
        small.id = sepika_core::ids::SectionId(3);
        small.shape = Some(sepika_core::section_shape::SectionShape::RcColumnRect {
            b: 390.0,
            d: 400.0,
            rebar: match small.shape.unwrap() {
                sepika_core::section_shape::SectionShape::RcColumnRect { rebar, .. } => rebar,
                _ => unreachable!(),
            },
        });
        small.width = 390.0;
        model.sections.push(small);
        model.elements[1].section = Some(sepika_core::ids::SectionId(3));
        let geometry = wall_619_geometry(&model).unwrap();
        let eligibility = geometry.columns.map(|(_, area, diameter)| {
            rc_wall_side_column_eligible(
                geometry.clear_length_mm,
                geometry.clear_height_mm,
                200.0,
                area,
                diameter,
            )
            .unwrap()
        });
        assert_eq!(eligibility, [true, false]);
        assert_eq!(
            rc_wall_type(5.0 / 24.0, eligibility.contains(&false), false),
            MemberRank::FD
        );
    }

    #[test]
    fn rc_wall_619_rejects_unknown_opening_shared_and_invalid_geometry_with_reason() {
        let mut model = single_wall_619_model(1500.0);
        let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let id = index.generated_elem_ids().next().unwrap();
        assert!(
            rc_wall_ds_geometry(expanded.element(id).unwrap(), &expanded, None)
                .unwrap_err()
                .contains("壁版の対応が不明")
        );
        model.wall_plates[0]
            .openings
            .push(sepika_core::model::WallOpening {
                reinforcement: None,
                width: 100.0,
                height: 100.0,
                offset: Some([500.0, 400.0]),
            });
        assert!(wall_619_geometry(&model)
            .unwrap_err()
            .contains("壁版 ID 0: 開口付き"));
        model.wall_plates[0].openings.clear();
        model.sections[0].width = f64::NAN;
        assert!(wall_619_geometry(&model).unwrap_err().contains("不正"));
        let mut model = single_wall_619_model(1500.0);
        model.nodes[3].coord[1] = 1.0;
        assert!(wall_619_geometry(&model)
            .unwrap_err()
            .contains("同一鉛直面"));
        for endpoint in [[6000.0, 0.0], [3000.0, 3000.0]] {
            let mut model = single_wall_619_model(1500.0);
            for (id, z) in [(4, 0.0), (5, 1900.0)] {
                let mut node = model.nodes[if z == 0.0 { 1 } else { 3 }].clone();
                node.id = sepika_core::ids::NodeId(id);
                node.coord = [endpoint[0], endpoint[1], z];
                model.nodes.push(node);
            }
            for (id, source, nodes) in [(4, 1, [4, 5]), (5, 3, [1, 4]), (6, 2, [3, 5])] {
                let mut member = model.elements[source].clone();
                member.id = ElemId(id);
                member.nodes = nodes.map(sepika_core::ids::NodeId).into_iter().collect();
                model.elements.push(member);
            }
            let boundary = [1, 4, 5, 3].map(sepika_core::ids::NodeId).to_vec();
            let plate = model.wall_plates[0].clone();
            let other_plate = model.add_enclosed_wall_plate_from_nodes(&boundary, plate);
            model.wall_regions.push(sepika_core::model::WallRegion {
                id: sepika_core::ids::WallRegionId(1),
                name: "共有側柱を持つ壁".into(),
                boundary,
                wall_plate_ids: vec![other_plate],
                posts: Vec::new(),
            });
            let error = wall_619_geometry(&model).unwrap_err();
            assert!(
                error.contains("側柱 ID 1") && error.contains("共有する側柱"),
                "{error}"
            );
        }
        let mut model = single_wall_619_model(1500.0);
        model.wall_regions[0]
            .wall_plate_ids
            .push(sepika_core::ids::WallPlateId(1));
        assert!(wall_619_geometry(&model)
            .unwrap_err()
            .contains("Qの負担範囲を確認できません"));
    }

    fn wall_with_parallel_frame_model() -> sepika_core::model::Model {
        let mut model = single_wall_619_model(1500.0);
        crate::app::rc_wall_side_column_tests::add_parallel_columns(&mut model);
        model
    }

    fn wall_with_parallel_frame_holding_app(model: sepika_core::model::Model) -> App {
        let mut app = crate::app::rc_wall_side_column_tests::wall_app(model);
        app.run_preparation();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        crate::app::tests::select_holding_points(&mut app);
        give_wall_candidate_fixture_independent_column_ranks(&mut app);
        app.confirm_test_rc_bonds();
        app
    }

    #[test]
    fn ds_excludes_both_wall_edges_but_keeps_an_external_girder_on_the_same_node() {
        use sepika_core::ids::NodeId;

        let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        model.elements[2].nodes.reverse();
        let mut node = model.nodes[3].clone();
        node.id = NodeId(4);
        node.coord[0] += 3000.0;
        model.stories[1].node_ids.push(node.id);
        let mut external = model.elements[2].clone();
        external.id = ElemId(5);
        external.nodes = [NodeId(3), node.id].into_iter().collect();
        model.nodes.push(node);
        model.elements.push(external);
        let ids = App::holding_rank_member_ids(&model);
        assert!(!ids.contains(&ElemId(2)));
        assert!(ids.contains(&ElemId(5)));
        let mut app = App::default();
        app.core.model = model;
        let reasons = app.holding_ds_conditions_unavailable_reason().unwrap();
        assert!(!reasons.contains("RC部材 ID 2:"), "{reasons}");
        assert!(!reasons.contains("RC部材 ID 3:"), "{reasons}");
        assert!(reasons.contains("RC部材 ID 5:"), "{reasons}");
        assert!(reasons.contains("接続梁 ID [5]"), "{reasons}");
        assert!(
            reasons.contains("接合部 節点 ID 3・部材 ID [1、5]"),
            "{reasons}"
        );
    }

    #[test]
    fn wall_girder_shear_material_and_saved_weight_do_not_control_ds() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::MaterialCategory;

        let mut model = wall_with_parallel_frame_model();
        let mut reference = wall_with_parallel_frame_holding_app(model.clone());
        reference.core.design_rank_auto = true;
        let expected = reference.compute_unconfirmed_holding_capacity().unwrap().0;
        let mut unused = model.materials[1].clone();
        unused.id = MaterialId(3);
        unused.category = MaterialCategory::Steel;
        unused.fy = None;
        model.sections[1].shear_rebar_material = Some(unused.id);
        model.materials.push(unused);
        let mut app = wall_with_parallel_frame_holding_app(model);
        app.core.design_rank_auto = true;
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let weights = &mut run.ds_evaluation.as_mut().unwrap().member_capacities_n;
        weights.retain(|(id, _)| *id != ElemId(2));
        weights.push((ElemId(2), 0.0));
        app.confirm_test_rc_bonds();
        let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
        assert!(!result.member_ranks.iter().any(|(id, _)| *id == ElemId(2)));
        assert!(result.member_ranks.iter().any(|(id, _)| *id == ElemId(4)));
        let story = &result.stories[0];
        let baseline = &expected.stories[0];
        assert_eq!(story.ds, baseline.ds);
        assert!((story.qu - baseline.qu).abs() < 1e-6);
        assert!((story.qun - baseline.qun).abs() < 1e-6);
        assert_eq!(
            app.core.scoped.ds_beta_u_by_story,
            reference.core.scoped.ds_beta_u_by_story
        );
        let csv = crate::summary::build_report_csv(&app);
        let row = csv
            .lines()
            .find(|line| line.contains("Ds判定 群耐力重み"))
            .unwrap();
        assert!(!row.contains("ElemId(2)"), "{row}");
        assert!(row.contains("ElemId(4)"), "{row}");
    }

    #[test]
    fn rc_wall_619_existing_ds_entry_uses_adopted_run_wall_response_and_reports_inputs() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = wall_with_parallel_frame_holding_app(wall_with_parallel_frame_model());
        app.core.design_rank_auto = true;
        let po = app.displayed_pushover().unwrap();
        let point = po.ds_evaluation.as_ref().unwrap_or_else(|| {
            let reason = po.capacity_curve.last().and_then(|last| {
                po.evaluation_point(
                    EvaluationPurpose::Ds,
                    SeismicDir::X,
                    last.step,
                    "Ds 採用点の確認".into(),
                )
                .err()
            });
            panic!("Ds 採用点なし: {:?}, {reason:?}", po.termination);
        });
        let wall_id = po.wall_capacities[0].0;
        let qw_n = po.wall_response_at(wall_id, point.step).unwrap().qw_n;
        assert!(qw_n.is_finite() && qw_n.abs() > 0.0);
        let expected_re = crate::summary::seismic_story_metrics_for_dir(&app, SeismicDir::X)[0]
            .re
            .clone()
            .unwrap();
        let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
        assert_eq!(result.stories[0].re, expected_re);
        assert!(result.member_ranks.iter().any(|(id, _)| *id == wall_id));
        let detail = &app.core.scoped.ds_wall_details[0];
        assert!(detail.contains(&format!("Q_Ds={qw_n:.3}")), "{detail}");
        assert!(
            detail.contains("t=200.000 mm, l_cc=3000.000 mm, Fc=24.000 N/mm²"),
            "{detail}"
        );
        assert!(detail.contains("内法 2600.000×1500.000 mm"), "{detail}");
        assert!(
            detail.contains("適用表: 通常") && detail.contains("2015年版引用"),
            "{detail}"
        );
        assert!(
            detail.contains(&format!("τu/Fc={:.9}", qw_n.abs() / 14_400_000.0)),
            "{detail}"
        );
        for auto in [false, true] {
            app.core.design_rank_auto = auto;
            let reason = app.compute_holding_capacity().err().unwrap();
            assert!(reason.contains("Ds判定保留"), "{reason}");
            assert!(reason.contains("RC非ヒンジ柱種別"), "{reason}");
            assert!(reason.contains("崩壊時応力・破壊形式"), "{reason}");
            assert!(!reason.contains("接合部 節点 ID"), "{reason}");
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
        let valid_results = app.core.scoped.results.clone();
        for mismatch in 0..4 {
            app.core.scoped.results = valid_results.clone();
            let bundle = app.core.scoped.results.as_mut().unwrap();
            let po = bundle.pushover_x.as_mut().unwrap();
            let point = po.ds_evaluation.as_mut().unwrap();
            match mismatch {
                0 => point.run_id.push_str("other"),
                1 => point.input_generation.push(0),
                2 => point.direction = SeismicDir::Y,
                _ => point.step = u32::MAX,
            }
            assert!(
                app.compute_holding_capacity().is_err(),
                "mismatch={mismatch}"
            );
            assert!(app.core.scoped.ds_wall_details.is_empty());
        }
        app.core.scoped.results = valid_results;
        app.core.model.materials[0].fc = Some(25.0);
        assert!(app.compute_holding_capacity().is_err());
        assert!(app.core.scoped.ds_wall_details.is_empty());
    }

    fn wall_shear_app(max_disp_mm: f64) -> App {
        wall_shear_app_with_layers(max_disp_mm, true, 1)
    }

    fn wall_shear_app_with_layers(max_disp_mm: f64, gravity: bool, layers: usize) -> App {
        use sepika_core::dof::Dof6Mask;
        use sepika_core::ids::{NodeId, SectionId, StoryId};
        use sepika_core::model::RcWallShearMethod;
        use sepika_core::section_shape::{RebarSize, SectionShape};

        let mut model = crate::app::rc_wall_side_column_tests::fixture::input_model();
        for node in &mut model.nodes[2..] {
            node.coord[2] = 5600.0;
            node.restraint = Dof6Mask::FREE;
        }
        model.stories[1].elevation = Some(5600.0);
        model.stories[1].weight_override = Some(20_000_000.0);
        model.stress_cfg.rc_wall_shear_method = RcWallShearMethod::ArakawaMin;
        model.wall_weight_generation = None;
        for gravity in &mut model.load_cases[0].nodal {
            gravity.values[2] = -1_500_000.0;
        }
        let SectionShape::RcColumnRect { rebar, .. } = model.sections[0].shape.as_mut().unwrap()
        else {
            panic!("RC側柱断面がありません");
        };
        rebar.main_dia = RebarSize::DiameterMm(35.0);
        let SectionShape::RcWall { pwv_ratio, .. } = model.sections[2].shape.as_mut().unwrap()
        else {
            panic!("RC耐力壁断面がありません");
        };
        *pwv_ratio = Some(0.012);
        for y_mm in [-3000.0, 3000.0] {
            let offset = model.nodes.len() as u32;
            for source in 0..4 {
                let mut node = model.nodes[source].clone();
                node.id = NodeId(offset + source as u32);
                node.coord[1] = y_mm;
                model.stories[node.story.unwrap().index()]
                    .node_ids
                    .push(node.id);
                model.nodes.push(node);
            }
            for source in 0..2 {
                let mut element = model.elements[source].clone();
                element.id = ElemId(model.elements.len() as u32);
                element.nodes.iter_mut().for_each(|node| node.0 += offset);
                model.elements.push(element);
            }
        }
        let mut columns: Vec<_> = [0, 1, 4, 5, 6, 7]
            .iter()
            .map(|&index| model.elements[index].clone())
            .collect();
        let upper_section = SectionId(model.sections.len() as u32);
        if layers > 1 {
            let source = &model.sections[0];
            let SectionShape::RcColumnRect { rebar, .. } = source.shape.clone().unwrap() else {
                unreachable!();
            };
            let mut section = SectionShape::RcColumnRect {
                b: 900.0,
                d: 900.0,
                rebar,
            }
            .to_section(upper_section, "上階柱".into());
            section.frame_use = source.frame_use;
            section.material = source.material;
            section.rebar_material = source.rebar_material;
            section.shear_rebar_material = source.shear_rebar_material;
            model.sections.push(section);
        }
        for layer in 1..layers {
            let mut story = model.stories.last().unwrap().clone();
            story.id = StoryId((layer + 1) as u32);
            story.name = format!("{}F", layer + 2);
            story.elevation = story.elevation.map(|elevation| elevation + 2800.0);
            story.weight_override = Some(500_000.0);
            story.node_ids.clear();
            for column in &mut columns {
                let mut node = model.nodes[column.nodes[1].index()].clone();
                node.id = NodeId(model.nodes.len() as u32);
                node.story = Some(story.id);
                node.coord[2] += 2800.0;
                story.node_ids.push(node.id);
                column.id = ElemId(model.elements.len() as u32);
                column.section = Some(upper_section);
                column.nodes[0] = column.nodes[1];
                column.nodes[1] = node.id;
                model.nodes.push(node);
                model.elements.push(column.clone());
            }
            model.stories.push(story);
        }

        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
        app.core.analysis_cfg.push_steps = 5;
        app.core.analysis_cfg.push_use_max_disp = true;
        app.core.analysis_cfg.push_use_drift_angle = false;
        app.core.analysis_cfg.push_max_disp = max_disp_mm;
        app.core.analysis_cfg.push_apply_long_term = gravity;
        app.core.design_rank = MemberRank::FA;
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
        app.run_preparation();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        crate::app::tests::select_holding_points(&mut app);
        app
    }

    #[test]
    fn current_wall_failure_csv_holds_when_loading_settings_change() {
        let mut app = wall_shear_app(500.0);
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("せん断破壊時のQu・βu"));
        assert!(csv.contains("壁脚せん断破壊"));
        app.core.analysis_cfg.push_steps += 1;
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("Ds・保有耐力の評価は保留"));
        assert!(!csv.contains("せん断破壊時のQu・βu"));
        assert!(!csv.contains("壁脚せん断破壊"));
    }

    #[test]
    fn wall_failure_with_same_step_confirmation_keeps_column_bond_ng() {
        use crate::app::result_validity::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        let step = saved.point.step;
        saved.test_column_bond_failure(ElemId(0));
        app.fail_test_rc_bond(ElemId(1));
        app.adopt_holding_evaluation(
            sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::HoldingCapacity,
        )
        .unwrap();
        let capacity = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[1];
        capacity.point.run_id.push_str("-別のQu用run");
        capacity.test_confirm_through_main_bars(
            ElemId(1),
            crate::app::result_validity::RcColumnLocalDirection::Y,
        );
        app.set_other_collapse(
            0,
            Some((
                step,
                OtherCollapseScope::Stories(vec![0]),
                "壁せん断破壊と同時の崩壊".into(),
            )),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        let checks = app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign);
        assert!(matches!(
            checks.for_member(ElemId(0)),
            RcBondAdoption::Failed(_)
        ));
        assert!(matches!(
            checks.for_member(ElemId(1)),
            RcBondAdoption::Failed(_)
        ));
        for auto in [false, true] {
            app.core.design_rank_auto = auto;
            let reason = app.compute_holding_capacity().err().unwrap();
            for text in [reason, crate::summary::build_report_csv(&app)] {
                assert!(
                    text.contains("付着不適合・設計上FD")
                        && text.contains("付着割裂の別途照査表 A-6 不適合"),
                    "{text}"
                );
            }
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
    }

    #[test]
    fn removing_earlier_collapse_restores_the_original_column_bond_failure() {
        use crate::app::result_validity::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        app.confirm_test_rc_bonds();
        let elem = ElemId(0);
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        saved.test_column_bond_failure(elem);
        let step = saved.point.step;
        app.set_other_collapse(
            0,
            Some((step - 1, OtherCollapseScope::Whole, "先行崩壊確認表".into())),
        )
        .unwrap();
        let check = |app: &App| {
            app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign)
                .for_member(elem)
        };
        assert!(matches!(check(&app), RcBondAdoption::Pending(_)));
        app.set_other_collapse(0, None).unwrap();
        assert!(matches!(check(&app), RcBondAdoption::Failed(_)));
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("付着不適合・設計上FD") && reason.contains("Quの採用保留"),
            "{reason}"
        );
    }

    #[test]
    fn independently_confirmed_collapse_uses_earlier_same_run_for_both_evaluations() {
        use crate::app::result_validity::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        let run = app.current_rc_wall_failure_run().unwrap();
        let failure_step = run.rc_wall_shear_break().unwrap().step;
        assert!(failure_step > 1);
        let run_id = run.wall_run.as_ref().unwrap().run_id.clone();
        let early_step = failure_step - 1;
        let early_force = run.confirmed_history.as_ref().unwrap()[early_step as usize].cuts[0]
            .evaluate()
            .unwrap();
        let apply = |app: &mut App, step| {
            app.set_other_collapse(
                0,
                Some((
                    step,
                    OtherCollapseScope::Stories(vec![0]),
                    "独立照査・層1・表4".into(),
                )),
            )
        };
        assert!(app
            .set_other_collapse(0, Some((early_step, OtherCollapseScope::Whole, " ".into())))
            .is_err());
        assert!(app
            .set_other_collapse(
                0,
                Some((
                    early_step,
                    OtherCollapseScope::Local {
                        layer: 0,
                        member: ElemId(u32::MAX)
                    },
                    "独立照査・範囲外部材".into()
                ))
            )
            .is_err());
        assert!(apply(&mut app, failure_step + 1).is_err());
        assert_eq!(app.displayed_pushover().unwrap().steps[0].load_factor, 0.0);
        let reason = apply(&mut app, 0).unwrap_err();
        assert!(reason.contains("水平加力後の確定ステップ"), "{reason}");
        apply(&mut app, failure_step).unwrap();
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        assert_eq!(
            app.core
                .scoped
                .holding_capacity_source
                .as_ref()
                .unwrap()
                .ds_point
                .step,
            failure_step
        );

        apply(&mut app, early_step).unwrap();
        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.run_id, run_id);
        assert_eq!(source.capacity_point.run_id, run_id);
        assert_eq!(source.ds_point.step, early_step);
        assert_eq!(source.capacity_point.step, early_step);
        assert_eq!(source.ds_forces[0].beta_u, early_force.beta_u);
        assert_eq!(candidate.stories[0].qu, early_force.qu_n.abs());
        assert!(source.rc_wall_failure_layers.is_empty());
        let (overall, details) = app.compute_holding_capacity_with_wall_failure();
        assert!(overall
            .err()
            .unwrap()
            .contains("全体・部分・局部崩壊形は採用保留"));
        assert!(details
            .iter()
            .any(|detail| detail.contains(&format!("先行崩壊 step {early_step}"))));

        let data = rmp_serde::to_vec_named(app.core.scoped.results.as_ref().unwrap()).unwrap();
        app.core.scoped.results = Some(rmp_serde::from_slice(&data).unwrap());
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("独立照査・層1・表4"));
        assert!(csv.contains("先行崩壊時のQu・βu"));
        assert!(!csv.contains("せん断破壊時のQu・βu"));

        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        saved
            .other_collapse
            .as_mut()
            .unwrap()
            .point
            .run_id
            .push_str("-別run");
        let error = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(error.contains("confirmed_run_mismatch"), "{error}");
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn brittle_qu_needs_a_separate_collapse_for_ds_and_survives_save() {
        use crate::app::result_validity::OtherCollapseScope;
        use sepika_core::model::RcBrittleMember;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        model.elements.pop();
        crate::app::rc_wall_side_column_tests::add_parallel_columns(&mut model);
        model
            .elements
            .retain(|e| e.section == Some(sepika_core::ids::SectionId(0)));
        for (i, elem) in model.elements.iter_mut().enumerate() {
            elem.id = ElemId(i as u32);
            elem.rigid_zone = Default::default();
        }
        for node in &mut model.nodes {
            if node.coord[2] > 0. {
                node.coord[2] = 1200.;
                node.restraint = sepika_core::dof::Dof6Mask(0b011100);
            }
        }
        model.stories[1].elevation = Some(1200.);
        model.stories[1].weight_override = Some(24_000_000.);
        let sel = &mut model.stress_cfg.rc_brittle[0];
        sel.coverage = "全柱の照査".into();
        sel.members = (0..4)
            .map(|i| RcBrittleMember {
                elem: ElemId(i),
                layer: 0,
                basis: "柱の破壊形式".into(),
            })
            .collect();
        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
        app.core.analysis_cfg.push_steps = 10;
        app.core.analysis_cfg.push_apply_long_term = false;
        app.core.design_rank = MemberRank::FD;
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame;
        app.run_preparation();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        crate::app::tests::select_holding_points(&mut app);
        let run = app.displayed_pushover().unwrap();
        assert!(run.has_brittle_break(), "{:?}", run.termination);
        let step = run.steps.len() as u32 - 1;
        app.adopt_holding_evaluation(Ds).unwrap();
        assert!(app
            .compute_unconfirmed_holding_capacity()
            .err()
            .unwrap()
            .contains("崩壊形"));
        app.set_other_collapse(
            0,
            Some((step, OtherCollapseScope::Whole, "全体崩壊の確認".into())),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.capacity_point.step, step);
        assert_eq!(source.ds_point.step, step);
        let path =
            std::env::temp_dir().join(format!("sepika-brittle-{}.ovika", std::process::id()));
        app.save_project_to(path.clone());
        let mut restored = App::default();
        restored.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(crate::summary::build_report_csv(&restored).contains("指定RC部材破壊時のQu"));
        restored.compute_unconfirmed_holding_capacity().unwrap();
        restored
            .set_other_collapse(
                0,
                Some((
                    step - 1,
                    OtherCollapseScope::Whole,
                    "先行する全体崩壊の確認".into(),
                )),
            )
            .unwrap();
        restored.confirm_test_rc_bonds();
        restored.compute_unconfirmed_holding_capacity().unwrap();
        let report = crate::summary::build_report_csv(&restored);
        assert!(report.contains("別途確認した先行崩壊時のQu・βu"));
        assert!(report.contains("指定RC部材破壊時の参考層せん断力"));
        let source = restored
            .core
            .scoped
            .holding_capacity_source
            .as_ref()
            .unwrap();
        assert_eq!(source.capacity_point.step, step - 1);
        assert_eq!(source.ds_point.step, step - 1);
        restored.core.model.stress_cfg.rc_brittle[0]
            .coverage
            .clear();
        assert!(restored.compute_unconfirmed_holding_capacity().is_err());
    }

    #[test]
    fn first_lateral_step_can_be_confirmed_when_gravity_is_omitted() {
        use crate::app::result_validity::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app_with_layers(500.0, false, 1);
        let run = app.displayed_pushover().unwrap();
        assert!(run.steps[0].load_factor > 0.0);
        assert!(run.rc_wall_shear_break().is_some(), "{:?}", run.termination);
        app.adopt_holding_evaluation(Ds).unwrap();
        app.set_other_collapse(
            0,
            Some((
                0,
                OtherCollapseScope::Whole,
                "別途照査・最初の加力点".into(),
            )),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.step, 0);
        assert_eq!(source.capacity_point.step, 0);
    }

    #[test]
    fn partial_collapse_report_uses_earlier_step_for_collapsed_and_other_layers() {
        use crate::app::result_validity::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.adopt_holding_evaluation(Ds).unwrap();
        let run = app.current_rc_wall_failure_run().unwrap_or_else(|| {
            let raw = app.displayed_pushover().unwrap();
            let model = holding_analysis_model(&app.core.model);
            panic!(
                "{:?}; {} steps; {:?}; {:?}",
                raw.termination,
                raw.steps.len(),
                raw.validated_rc_wall_shear_break(&model),
                raw.rc_wall_shear.as_ref().map(|history| &history.issues)
            );
        });
        let step = run.rc_wall_shear_break().unwrap().step - 1;
        let force = run.confirmed_history.as_ref().unwrap()[step as usize].cuts[2]
            .evaluate()
            .unwrap();
        let value = format!(
            "参考層せん断力={:.3} kN βu={:.6}",
            force.qu_n.abs() / 1000.0,
            force.beta_u
        );
        for layers in [vec![], vec![0, 0], vec![0, 3]] {
            assert!(app
                .set_other_collapse(
                    0,
                    Some((
                        step,
                        OtherCollapseScope::Stories(layers),
                        "別途照査・範囲不正".into()
                    ))
                )
                .is_err());
        }
        app.set_other_collapse(
            0,
            Some((
                step,
                OtherCollapseScope::Stories(vec![0, 1]),
                "別途照査・複数層".into(),
            )),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("層1 別途確認した先行崩壊時のQu・βu"));
        assert!(csv.contains("層2 別途確認した先行崩壊時のQu・βu"));
        assert!(csv.lines().any(|line| line
            .contains("層3 先行崩壊時の非崩壊階の参考層せん断力とβu")
            && line.contains(&value)));
        assert!(csv.contains("層3 後行する壁せん断終局の参考値"));
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!((rows[0].layer, rows[0].step), (2, step));
        assert!(csv.contains("設計用Ds=0.300"), "{rows:?}");
        assert!(!csv.contains("非崩壊階の別途Ds応力は採用保留"));
    }

    #[test]
    fn first_wall_failure_uses_design_ds_for_upper_floors_without_assigning_qu() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.confirm_test_rc_bonds();
        let step = app
            .displayed_pushover()
            .unwrap()
            .rc_wall_shear_break()
            .unwrap()
            .step;
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows.len(), 2);
        for (i, row) in rows.iter().enumerate() {
            assert_eq!((row.layer, row.step), (i + 1, step));
            let design = row.design.as_ref().unwrap();
            assert_eq!(design.ds, 0.30);
            assert_eq!(design.beta_u, 0.0);
            let metrics = crate::summary::seismic_story_metrics_for_dir(&app, row.direction);
            match &metrics[row.layer].fes {
                Ok(_) => assert!(*design.qun_n.as_ref().unwrap() > 0.0),
                Err(reason) => assert_eq!(design.qun_n.as_ref().unwrap_err(), reason),
            }
        }
        assert!(rows[0]
            .design
            .as_ref()
            .unwrap()
            .qun_n
            .as_ref()
            .unwrap_err()
            .contains("Re 算定不能"));
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        assert_eq!(candidate.stories.len(), 1);
        let (overall, details) = app.compute_holding_capacity_with_wall_failure();
        assert!(overall.is_err());
        assert!(
            details.iter().any(|line| line.contains("層2 非崩壊階")
                && line.contains("Qun未算定")
                && !line.contains("Qu=")),
            "{details:?}"
        );
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("過小評価") && csv.contains("層3 非崩壊階"));
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap()
            .confirmed_history
            .as_mut()
            .unwrap()[step as usize]
            .cuts[2]
            .external_n += 1.0e9;
        assert!(app.noncollapsed_story_design_ds().is_err());
        assert!(!crate::summary::build_report_csv(&app).contains("設計用Ds=0.300"));
    }

    #[test]
    fn missing_member_capacity_holds_only_its_own_noncollapsed_floor() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.core.design_rank_auto = true;
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let step = run.rc_wall_shear_break().unwrap().step;
        let missing = run.confirmed_history.as_ref().unwrap()[step as usize].cuts[2].forces[0].elem;
        run.ds_evaluation
            .as_mut()
            .unwrap()
            .member_capacities_n
            .retain(|(id, _)| *id != missing);
        app.confirm_test_rc_bonds();
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows.len(), 2);
        assert!(rows[0].design.is_ok(), "{rows:?}");
        assert!(
            rows[1].design.as_ref().unwrap_err().contains("耐力入力"),
            "{rows:?}"
        );
    }

    #[test]
    fn unresolved_wall_shear_holds_current_and_previously_saved_purpose_points() {
        use sepika_solver::nonlinear::pushover::{
            story_response::EvaluationPurpose::{Ds, HoldingCapacity},
            PushoverTermination,
        };
        let mut app = wall_shear_app(2.0);
        for purpose in [Ds, HoldingCapacity] {
            app.adopt_holding_evaluation(purpose).unwrap();
        }
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let run = bundle.pushover_x.as_mut().unwrap();
        assert!(run.rc_wall_shear_break().is_none());
        let completed = run.termination.clone();
        let unresolved = PushoverTermination::RcWallShearLimit {
            load_factor: run.steps.last().unwrap().load_factor,
            reason: "壁脚の耐力算定条件を確認できません".into(),
        };
        run.termination = unresolved.clone();
        for input in &mut bundle.holding_evaluations {
            input.run.termination = unresolved.clone();
        }
        let assert_held = |app: &mut App| {
            let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
            assert!(reason.contains("せん断終局が未確定"), "{reason}");
            let csv = crate::summary::build_report_csv(app);
            assert!(csv.contains("壁脚の耐力算定条件を確認できません"));
            assert!(!csv.contains("Ds判定採用点"));
            assert!(!csv.contains("保有耐力比較採用点"));
            assert!(!csv.contains("層1 符号付き層切断面力[N]"));
        };
        assert_held(&mut app);
        assert!(app
            .adopt_holding_evaluation(Ds)
            .unwrap_err()
            .contains("せん断終局が未確定"));
        assert!(app.adopt_holding_evaluation(HoldingCapacity).is_err());
        let saved = rmp_serde::to_vec_named(app.core.scoped.results.as_ref().unwrap()).unwrap();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        bundle
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == Ds)
            .unwrap()
            .run
            .termination = completed;
        let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(reason.contains("せん断終局が未確定"), "{reason}");
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .clear();
        assert_held(&mut app);
        app.core.scoped.results = Some(rmp_serde::from_slice(&saved).unwrap());
        app.core.analysis_cfg.push_steps += 1;
        assert_held(&mut app);
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("目的別参照run"));
        assert!(!csv.contains("目的別採用run"));
    }

    #[test]
    fn wall_failure_in_one_purpose_cannot_mix_with_another_runs_earlier_response() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::{
            Ds, HoldingCapacity,
        };
        for (first, second) in [(Ds, HoldingCapacity), (HoldingCapacity, Ds)] {
            let mut app = wall_shear_app(2.0);
            assert!(app
                .displayed_pushover()
                .unwrap()
                .rc_wall_shear_break()
                .is_none());
            app.adopt_holding_evaluation(first).unwrap();
            let original = app
                .displayed_pushover()
                .unwrap()
                .wall_run
                .as_ref()
                .unwrap()
                .run_id
                .clone();
            app.core.analysis_cfg.push_max_disp = 500.0;
            app.run_pushover();
            crate::app::tests::select_holding_points(&mut app);
            let run = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let step = run.rc_wall_shear_break().unwrap().step;
            let failure_run = run.wall_run.as_ref().unwrap().run_id.clone();
            assert_ne!(failure_run, original);
            app.adopt_holding_evaluation(second).unwrap();
            app.confirm_test_rc_bonds();
            let evaluation = app.compute_unconfirmed_holding_capacity();
            if second == Ds {
                evaluation.unwrap();
                let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
                assert_eq!(source.capacity_point.run_id, failure_run);
                assert_eq!(source.ds_point.run_id, failure_run);
                assert_eq!(source.capacity_point.step, step);
                assert_eq!(source.ds_point.step, step);
            } else {
                let reason = evaluation.err().expect("同一破壊時点での照査が必要");
                assert!(
                    reason.contains("保有耐力比較用runだけでRC耐力壁がせん断破壊"),
                    "{reason}"
                );
                assert!(app.core.scoped.holding_capacity_source.is_none());
            }
        }
    }

    #[test]
    fn negative_pushover_uses_its_own_wall_forces_and_preserves_positive_adoption() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        use sepika_solver::nonlinear::pushover::PushoverSign::{Negative, Positive};

        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        app.core.analysis_cfg.push_sign = Negative;
        assert!(app.current_rc_wall_report_run().is_none());
        assert!(app.compute_unconfirmed_holding_capacity().is_err());

        app.run_pushover();
        crate::app::tests::select_holding_points(&mut app);
        let step = app
            .displayed_pushover()
            .unwrap()
            .rc_wall_shear_break()
            .unwrap()
            .step;
        app.adopt_holding_evaluation(Ds).unwrap();
        let signs: Vec<_> = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations
            .iter()
            .map(|entry| entry.conditions.push_sign)
            .collect();
        assert_eq!(signs, vec![Positive, Negative]);
        let run = app.current_rc_wall_failure_run().unwrap();
        assert_eq!(run.wall_run.as_ref().unwrap().sign, Negative);
        let report = crate::summary::rc_wall_shear_failure_rows(&app.core.model, run, None);
        assert!(report
            .iter()
            .any(|(_, value)| value.contains(&format!("加力=Negative step={step}"))));
        assert!(report
            .iter()
            .any(|(_, value)| value.contains("符号付き層切断面力=-")));

        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.run_id, source.capacity_point.run_id);
        assert_eq!(source.ds_point.step, step);
        assert!(source.ds_forces[0].qu_n < 0.0);
        assert_eq!(candidate.stories[0].qu, source.ds_forces[0].qu_n.abs());
    }

    #[test]
    fn wall_failure_overrides_earlier_reference_and_uses_one_state_for_qu_beta_and_ds() {
        use sepika_solver::nonlinear::pushover::story_response::{EvaluationPurpose, ForceGroup};
        let mut app = wall_shear_app(500.0);
        let (step, qu_n, beta_u) = {
            let run = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let step = run.rc_wall_shear_break().unwrap().step;
            let cut = &run
                .confirmed_history
                .as_ref()
                .unwrap()
                .iter()
                .find(|r| r.step == step)
                .unwrap()
                .cuts[0];
            let qu_n = cut.forces.iter().map(|force| force.force_n).sum::<f64>();
            let wall_n = cut
                .forces
                .iter()
                .filter(|force| force.group == ForceGroup::Wall)
                .map(|force| force.force_n)
                .sum::<f64>();
            assert!(step > 1);
            run.ds_evaluation.as_mut().unwrap().step = step - 1;
            run.capacity_evaluation = None;
            (step, qu_n, wall_n / qu_n)
        };
        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.step, step);
        assert_eq!(source.capacity_point.step, step);
        assert_eq!(source.ds_point.run_id, source.capacity_point.run_id);
        assert!((candidate.stories[0].qu - qu_n).abs() < 1e-6);
        assert!((source.ds_forces[0].beta_u - beta_u).abs() < 1e-12);
        assert!((0.0..=1.0).contains(&beta_u) && beta_u > 0.0);
        let expected_ds = if beta_u <= 0.3 {
            0.40
        } else if beta_u <= 0.7 {
            0.45
        } else {
            0.55
        };
        assert_eq!(candidate.stories[0].ds, expected_ds);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let saved = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations[0];
        assert_eq!(saved.point.step, step);
        assert!(saved
            .run
            .confirmed_history
            .as_ref()
            .unwrap()
            .iter()
            .any(|r| r.step == step));
        let report = crate::summary::rc_wall_shear_failure_rows(&app.core.model, &saved.run, None);
        assert!(report
            .iter()
            .any(|(_, text)| text.contains(&format!("Qu={:.3} kN βu={beta_u:.6}", qu_n / 1000.0))));
        app.confirm_test_rc_bonds();
        let (overall, wall_failure) = app.compute_holding_capacity_with_wall_failure();
        let Err(reason) = overall else {
            panic!("壁の破壊時点だけでは全体の採用条件を満たさない");
        };
        assert!(
            reason.contains("全体・部分・局部崩壊形は採用保留"),
            "{reason}"
        );
        assert!(!reason.contains("壁せん断破壊時のβuは採用保留"), "{reason}");
        assert!(wall_failure
            .iter()
            .any(|row| row.contains(&format!("Ds候補={expected_ds:.3}"))));
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        saved.run.rc_wall_shear.as_mut().unwrap().checks[step as usize].checks[0].ultimate_n *= 1.2;
        assert!(app.current_rc_wall_failure_run().is_none());
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("せん断照査が同じ確定壁応答と不整合"),
            "{reason}"
        );
    }

    fn rebar() -> RcBeamRebar {
        RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![4, 2],
            bottom: vec![3, 2],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        }
    }

    fn side(top: bool, shear: f64) -> (MemberRank, f64, f64, f64, f64) {
        let rebar = rebar();
        let bending = rebar.bending_steel(600.0, top);
        let (rank, qmu, qsu) = rank_new_rc_beam_side(
            300.0,
            600.0,
            &rebar,
            top,
            345.0,
            24.0,
            rebar.pw(300.0),
            295.0,
            3000.0,
            0.0,
            shear,
        );
        (
            rank,
            qmu,
            qsu,
            bending.tension.area_mm2,
            bending.tension.effective_depth_mm,
        )
    }

    #[test]
    fn 新型_rc梁の上下引張側を個別評価する() {
        use sepika_core::rc_capacity::{rc_qmu_simple, RcCapacityInput};

        let rebar = rebar();
        let expected = |top| {
            let bending = rebar.bending_steel(600.0, top);
            rc_qmu_simple(&RcCapacityInput {
                b: 300.0,
                d: 600.0,
                at: bending.tension.area_mm2,
                d_eff: bending.tension.effective_depth_mm,
                sigma_y: 345.0,
                fc: 24.0,
                pw: rebar.pw(300.0),
                sigma_wy: 295.0,
                clear_span: 3000.0,
                sigma_0: 0.0,
            })
        };
        let top = side(true, 0.0);
        let bottom = side(false, 0.0);
        assert_eq!(top.1, expected(true));
        assert_eq!(bottom.1, expected(false));
        assert_ne!((top.3, top.4, top.1), (bottom.3, bottom.4, bottom.1));

        assert_eq!(
            worst_rc_beam_rank(MemberRank::FA, MemberRank::FD),
            MemberRank::FD
        );
        assert_eq!(
            worst_rc_beam_rank(MemberRank::FC, MemberRank::FB),
            MemberRank::FC
        );
    }

    fn rank_input() -> (
        Material,
        Material,
        Material,
        sepika_solver::nonlinear::pushover::PushoverMemberResponse,
    ) {
        let steel = |id, name: &str, fy| Material {
            id: sepika_core::ids::MaterialId(id),
            name: name.into(),
            category: sepika_core::model::MaterialCategory::Steel,
            young: 200_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(fy),
            concrete_class: Default::default(),
            strength_factor: None,
        };
        (
            Material {
                id: sepika_core::ids::MaterialId(1),
                name: "concrete".into(),
                category: sepika_core::model::MaterialCategory::Concrete,
                young: 25_000.0,
                poisson: 0.2,
                density: 0.0,
                shear: None,
                fc: Some(24.0),
                fy: None,
                concrete_class: Default::default(),
                strength_factor: None,
            },
            steel(2, "SD345", 345.0),
            steel(3, "SD295", 295.0),
            sepika_solver::nonlinear::pushover::PushoverMemberResponse {
                elem: ElemId(3),
                m_strong: 0.0,
                m_weak: 0.0,
                shear_strong: 0.0,
                shear_weak: 0.0,
                axial: 0.0,
                rp: 0.0,
                horizontal_force: 0.0,
                wall_shear_signed: None,
                rc_ultimate_shear: None,
                rc_beam_ultimate_shear: None,
                rc_column_actions: None,
                rc_column_table_compression_n: None,
                rc_column_table_shear_n: None,
                rc_column_force_issue: None,
            },
        )
    }

    #[test]
    fn 新型_rc梁の不正入力は識別情報付きで失敗する() {
        let rebar = rebar();
        let (mat, main_steel, shear_steel, response) = rank_input();
        let elem = ElemId(3);
        let section = sepika_core::ids::SectionId(4);
        let unset = RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(0.0),
            top: vec![],
            bottom: vec![],
            cover: 0.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(0.0),
                pitch: 0.0,
                legs: 0,
            },
        };
        let rank = |rebar: &RcBeamRebar, mat: &Material, rebar_mat, shear_mat, span| {
            rank_new_rc_beam(
                elem, section, 300.0, 600.0, rebar, mat, rebar_mat, shear_mat, &response, span,
            )
        };
        let valid = rank(&rebar, &mat, Some(&main_steel), Some(&shear_steel), 3000.0);
        assert!(valid.is_ok(), "正常入力で失敗: {valid:?}");
        let assert_error = |result: Result<MemberRank, String>, reason: &str| {
            let error = result.unwrap_err();
            assert!(error.contains("部材 ElemId(3)"), "{error}");
            assert!(error.contains("断面 SectionId(4)"), "{error}");
            assert!(error.contains(reason), "{error}");
        };
        let mut invalid = rebar.clone();
        invalid.top[0] = 0;
        assert_error(
            rank(
                &invalid,
                &mat,
                Some(&main_steel),
                Some(&shear_steel),
                3000.0,
            ),
            "配筋形状が不正",
        );
        assert_error(
            rank(&unset, &mat, Some(&main_steel), Some(&shear_steel), 3000.0),
            "配筋が未設定",
        );
        let mut no_fc = mat.clone();
        no_fc.fc = None;
        assert_error(
            rank(
                &rebar,
                &no_fc,
                Some(&main_steel),
                Some(&shear_steel),
                3000.0,
            ),
            "Fc が未設定",
        );
        let mut zero_fc = mat.clone();
        zero_fc.fc = Some(0.0);
        assert_error(
            rank(
                &rebar,
                &zero_fc,
                Some(&main_steel),
                Some(&shear_steel),
                3000.0,
            ),
            "Fc が未設定",
        );
        assert_error(
            rank(&rebar, &mat, Some(&main_steel), Some(&shear_steel), 0.0),
            "内法スパン",
        );
        let mut no_fy = mat.clone();
        no_fy.fy = None;
        assert_error(
            rank(&rebar, &no_fy, None, Some(&shear_steel), 3000.0),
            "主筋の降伏強度",
        );
        assert_error(
            rank(&rebar, &mat, Some(&main_steel), None, 3000.0),
            "せん断補強筋の降伏強度",
        );
    }

    #[test]
    fn ds871_diagonal_wall_candidate_uses_local_shear_without_confirming_conditions() {
        use sepika_core::section_shape::SectionShape;
        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(
            single_wall_619_model(1500.0),
        ));
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
        app.core.analysis_cfg.push_use_drift_angle = false;
        app.core.analysis_cfg.push_use_max_disp = true;
        app.core.analysis_cfg.push_max_disp = 1.0;
        app.core.analysis_cfg.push_steps = 4;
        let section = &mut app.core.model.sections[2];
        section.shape = Some(SectionShape::RcWall {
            thickness: 150.0,
            ps: 0.012,
            pwh_ratio: Some(0.012),
            pwv_ratio: Some(0.012),
        });
        section.area = 150.0 * 1000.0;
        let c = std::f64::consts::FRAC_1_SQRT_2;
        for node in &mut app.core.model.nodes {
            let [x, y, z] = node.coord;
            node.coord = [c * (x - y), c * (x + y), z];
        }
        for elem in &mut app.core.model.elements {
            let [x, y, z] = elem.local_axis.ref_vector;
            elem.local_axis.ref_vector = [c * (x - y), c * (x + y), z];
        }
        app.run_preparation();
        app.run_static_all();
        app.run_pushover();
        app.run_seismic(SeismicDir::Y);
        crate::app::tests::select_holding_points(&mut app);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let po = app.displayed_pushover().unwrap();
        let last = po.wall_history.as_ref().unwrap().last().unwrap();
        let wall = po.wall_response_at(last.elem, last.step).unwrap();
        assert!(
            wall.qw_n.abs() > 100.0,
            "実壁の局所せん断は有限非ゼロ: Qw={}, Qdir={}, steps={}",
            wall.qw_n,
            wall.qdir_n,
            po.steps.len()
        );
        assert!((wall.qw_n.abs() - wall.qdir_n.abs()).abs() > 10.0);
        assert!((wall.inplane_axis[0].abs() - c).abs() < 1e-12);
        assert!((wall.inplane_axis[1].abs() - c).abs() < 1e-12);
        let elem_id = last.elem;
        let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        let elem = expanded.element(elem_id).unwrap();
        let geom = sepika_core::model::wall_element_geometry(elem, &expanded).unwrap();
        let fc = expanded.element_material(elem).unwrap().fc.unwrap();
        let expected_detail = format!("τu/Fc={:.9}", wall.qw_n.abs() / (fc * 150.0 * geom.lw));
        let projected_detail = format!("τu/Fc={:.9}", wall.qdir_n.abs() / (fc * 150.0 * geom.lw));
        assert_ne!(expected_detail, projected_detail);
        app.core.design_rank_auto = true;
        app.core.wall_structure = true;
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("階1") && reason.contains("方向間連成"),
            "{reason}"
        );
        // 局所せん断力の部材ランクだけを照合するため、層評価は成立済みの入力を与える。
        for (key, response) in &mut app.core.scoped.results.as_mut().unwrap().statics {
            if matches!(key, crate::app::StaticCaseKey::Seismic(_)) {
                let [(_, Ok(Some(mut rigidity)))] = response.story_rigidity.as_slice() else {
                    panic!("剛床の層評価が記録されていません");
                };
                rigidity.translational_stiffness_n_per_mm[1] = 0.0;
                response.story_rigidity = vec![(sepika_core::ids::StoryId(1), Ok(Some(rigidity)))];
            }
        }
        give_wall_candidate_fixture_independent_column_ranks(&mut app);
        let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(reason.contains("柱梁群を持たない構造"), "{reason}");
        assert!(app
            .core
            .scoped
            .ds_wall_details
            .iter()
            .any(|detail| detail.contains(&expected_detail)));
        assert!(app
            .core
            .scoped
            .ds_wall_details
            .iter()
            .all(|detail| !detail.contains(&projected_detail)));
    }
}
