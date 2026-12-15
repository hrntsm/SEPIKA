//! 静的解析のファサード [`Analysis`]。
//!
//! 基準剛性の分解を固有値・周期と共有し、静的解析はケース種別・応力設定を採用する。
//! 地震荷重の生成は `seismic`、設定型は `config`、入力検証は [`precheck`] が受け持つ。

use crate::common::constraint::Reducer;
use crate::common::member_response::StaticMemberResponses;
use crate::dynamic::damping::Damping;
use crate::dynamic::eigen::{self, ModalResult};
use crate::dynamic::timehistory::{GroundMotion, NewmarkCfg, ResponseResult};
use crate::statics::linear::{
    has_tension_only_brace, solve_static_case, uses_long_axial_stiffness,
    ShortTermComponentSolution, SignedAiStorySolution, StaticOnce, StaticSolveExtras,
    StaticStiffness, StoryElementForces, TENSION_ONLY_MAX_ITER,
};

pub type StaticResult = StaticOnce;
use sepika_core::dof::{Dof, DofMap, DOF_PER_NODE};
use sepika_core::ids::{LoadCaseId, NodeId};
use sepika_core::model::{LoadCase, Model};
use sepika_math::solver::SolveError;
use std::collections::HashSet;

mod combination;
mod config;
pub mod precheck;
mod rigid_floor;
mod seismic;
pub use rigid_floor::rigid_floor_response;

pub use combination::StaticBatch;
pub use config::{AiMode, SeismicCfg, SeismicDir};
pub use seismic::{
    approximate_period_s, base_elevation, build_seismic_load_case_from_model,
    build_standard_seismic_cases, building_height_mm, ground_elevation,
    seismic_distribution_and_layers, seismic_distribution_for_model, seismic_layer_resultants,
    standard_seismic_cases, steel_height_ratio, validate_basement_ground,
    validate_standard_seismic_diaphragms, SeismicDistribution, SeismicForceResultant,
    SeismicLayerResultant,
};

/// 解析が実際に解いた荷重ケースまたは組合せ。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ConfirmedStaticSource {
    Case(LoadCaseId),
    Combination(String),
}

/// 計算モデル・実効係数と一体の線形静的解析結果。
pub struct ConfirmedStaticResult<'m> {
    model: &'m Model,
    source: ConfirmedStaticSource,
    terms: Vec<(LoadCaseId, f64)>,
    result: StaticOnce,
}

impl ConfirmedStaticResult<'_> {
    pub fn model(&self) -> &Model {
        self.model
    }

    pub fn source(&self) -> &ConfirmedStaticSource {
        &self.source
    }

    pub fn effective_terms(&self) -> &[(LoadCaseId, f64)] {
        &self.terms
    }

    pub fn result(&self) -> &StaticOnce {
        &self.result
    }

    /// この結果の部材断面力と区間応答を参照する。別結果の断面力は指定できない。
    ///
    /// ```compile_fail
    /// # use sepika_solver::statics::analysis::ConfirmedStaticResult;
    /// fn mix(a: &ConfirmedStaticResult<'_>, b: &ConfirmedStaticResult<'_>) {
    ///     let _ = a.member_responses(&b.result().member_forces);
    /// }
    /// ```
    pub fn member_responses(&self) -> Result<StaticMemberResponses<'_>, &'static str> {
        StaticMemberResponses::from_solved(self.model, &self.terms, &self.result.member_forces)
    }
}

pub struct Analysis<'m> {
    model: &'m Model,
    dofmap: DofMap,
    reducer: Reducer,
    reference_stiffness: StaticStiffness,
    /// SemiPrecise の 1 次固有周期キャッシュ [s]。固有周期は載荷方向に依存しない
    /// ため、同一 `Analysis` 上で X・Y 両方向の地震荷重を構築しても固有値解析は
    /// 1 回で済む（`build_seismic_load_case`）。
    semi_precise_t: std::sync::OnceLock<f64>,
    long_stiffness: std::sync::OnceLock<Result<StaticStiffness, SolveError>>,
}

impl<'m> Analysis<'m> {
    /// 解析前にモデルの静的検証（`Model::validate` の不変条件・参照整合・拘束・
    /// 断面/材料割当・孤立節点）を行い、問題があればユーザー向けの日本語診断
    /// メッセージ付きでエラーを返す。
    pub fn prepare(model: &'m Model) -> Result<Self, SolveError> {
        Self::prepare_with_fixed_rz(model, &HashSet::new())
    }

    /// 指定節点の Rz を追加拘束し、元モデルの部材剛性で線形解析を準備する。
    /// 元の剛床連動を保つには、追加拘束するマスターとその従属節点をすべて指定する。
    pub fn prepare_with_fixed_rz(
        model: &'m Model,
        fixed_rz: &HashSet<NodeId>,
    ) -> Result<Self, SolveError> {
        sepika_math::parallelism::apply_to_faer();
        precheck::precheck_model(model)?;
        let dofmap = DofMap::build_with_fixed_rz(model, fixed_rz);
        let reducer = Reducer::build(model, &dofmap);
        let reference_stiffness = StaticStiffness::build(model, &dofmap, &reducer, false)?;

        Ok(Self {
            model,
            dofmap,
            reducer,
            reference_stiffness,
            semi_precise_t: std::sync::OnceLock::new(),
            long_stiffness: std::sync::OnceLock::new(),
        })
    }

    fn zero_result(&self) -> StaticOnce {
        let layer_count = self.model.layers().len();
        StaticOnce {
            story_shears: Some(std::array::from_fn(|_| vec![0.0; layer_count])),
            disp: vec![[0.0; 6]; self.model.nodes.len()],
            ..StaticOnce::empty()
        }
    }

    fn solve_and_recover(&self, load_case: &LoadCase) -> Result<StaticOnce, SolveError> {
        self.solve_with_extras(load_case, StaticSolveExtras::None)
    }

    fn solve_with_extras(
        &self,
        load_case: &LoadCase,
        extras: StaticSolveExtras<'_>,
    ) -> Result<StaticOnce, SolveError> {
        let iterative =
            self.model.stress_cfg.tension_only_iteration && has_tension_only_brace(self.model);
        let fixed = if iterative {
            None
        } else if uses_long_axial_stiffness(self.model, load_case.kind) {
            let stiffness = self.long_stiffness.get_or_init(|| {
                StaticStiffness::build(self.model, &self.dofmap, &self.reducer, true)
            });
            Some(stiffness.as_ref().map_err(Clone::clone)?)
        } else {
            Some(&self.reference_stiffness)
        };
        solve_static_case(
            self.model,
            &self.dofmap,
            &self.reducer,
            load_case,
            fixed,
            TENSION_ONLY_MAX_ITER,
            extras,
        )
    }

    /// 標準 EX/EY を解き、壁負担割合の代わりに各層下端を横切る要素の水平力を返す。
    pub fn linear_static_with_story_element_forces(
        &self,
        load_case: &LoadCase,
    ) -> Result<(StaticOnce, Vec<StoryElementForces>), SolveError> {
        let solved = self.ai_story_element_forces(load_case, false, false)?;
        Ok((solved.response, solved.cuts))
    }

    /// 標準 EX/EY の指定方向を独立に解き、符号付きの層切断力を返す。
    /// 無効な引張専用筋かいの軸剛性はゼロとし、架構が不安定ならエラーを返す。
    pub fn signed_ai_story_element_forces(
        &self,
        load_case: &LoadCase,
        reverse: bool,
    ) -> Result<SignedAiStorySolution, SolveError> {
        self.ai_story_element_forces(load_case, reverse, true)
    }

    fn ai_story_element_forces(
        &self,
        load_case: &LoadCase,
        reverse: bool,
        strict: bool,
    ) -> Result<SignedAiStorySolution, SolveError> {
        let axis =
            sepika_core::model::standard_seismic_case_axis(&load_case.name).ok_or_else(|| {
                SolveError::InvalidInput(
                    "要素の層切断力を取得できるのは標準 EX・EY のみです".into(),
                )
            })?;
        load_case
            .validate_standard_seismic_loads()
            .map_err(SolveError::InvalidInput)?;
        validate_standard_seismic_diaphragms(self.model)?;
        let reversed;
        let load_case = if reverse {
            reversed = LoadCase {
                name: format!("{} 負方向", load_case.name),
                nodal: load_case
                    .nodal
                    .iter()
                    .cloned()
                    .map(|mut row| {
                        row.values[axis] = -row.values[axis];
                        row
                    })
                    .collect(),
                ..load_case.clone()
            };
            &reversed
        } else {
            load_case
        };
        let mut cuts = Vec::new();
        let mut inactive_braces = Vec::new();
        let response = self.solve_with_extras(
            load_case,
            StaticSolveExtras::StoryCuts(axis, &mut cuts, &mut inactive_braces, strict),
        )?;
        Ok(SignedAiStorySolution {
            response,
            cuts,
            inactive_braces,
        })
    }

    /// 短期成分を合成して解き、無効筋かいを軸剛性ゼロとする同じ系で成分を回収する。
    pub fn short_term_load_components(
        &self,
        name: &str,
        components: &[LoadCase],
    ) -> Result<ShortTermComponentSolution, SolveError> {
        let combined = LoadCase {
            id: LoadCaseId(0),
            origin: Default::default(),
            name: format!("荷重組合せ {name}"),
            kind: sepika_core::model::LoadCaseKind::Seismic,
            nodal: components
                .iter()
                .flat_map(|case| case.nodal.iter().cloned())
                .collect(),
            member: components
                .iter()
                .flat_map(|case| case.member.iter().cloned())
                .collect(),
        };
        let mut results = Vec::with_capacity(components.len());
        let mut inactive_braces = Vec::new();
        let total = self.solve_with_extras(
            &combined,
            StaticSolveExtras::Components(components, &mut results, &mut inactive_braces),
        )?;
        Ok(ShortTermComponentSolution {
            total,
            components: results,
            inactive_braces,
        })
    }

    /// 不存在の荷重ケース ID は、拘束状態に関係なく ID を含む `SolveError::InvalidInput` を返す。
    pub fn linear_static(&self, lc: LoadCaseId) -> Result<StaticOnce, SolveError> {
        let load_case = self
            .model
            .load_cases
            .iter()
            .find(|c| c.id == lc)
            .ok_or_else(|| {
                SolveError::InvalidInput(format!("荷重ケース {} が存在しません", lc.0))
            })?;
        self.solve_and_recover(load_case)
    }

    /// 指定ケースを解き、計算モデルと結果を一体に返す。
    pub fn confirmed_linear_static(
        &self,
        lc: LoadCaseId,
    ) -> Result<ConfirmedStaticResult<'m>, SolveError> {
        Ok(ConfirmedStaticResult {
            model: self.model,
            source: ConfirmedStaticSource::Case(lc),
            terms: vec![(lc, 1.0)],
            result: self.linear_static(lc)?,
        })
    }

    /// 節点の Fx・Fy・Mz 各単位荷重に対する軸順 Ux・Uy・Rz の変位を返す（行が変位、列が荷重）。
    /// 基準弾性剛性を用いる。節点がない場合、3成分が独立自由度でない場合、荷重依存の剛性を使うモデルでは Err。
    pub fn nodal_planar_flexibility(&self, node: NodeId) -> Result<[[f64; 3]; 3], SolveError> {
        if self.model.node(node).is_none() {
            return Err(SolveError::InvalidInput(format!(
                "節点{}が存在しません",
                node.0
            )));
        }
        if self.model.stress_cfg.tension_only_iteration && has_tension_only_brace(self.model) {
            return Err(SolveError::InvalidInput(
                "引張専用ブレースの活動状態が加力によって変わります".into(),
            ));
        }
        let indices = [Dof::Ux, Dof::Uy, Dof::Rz].map(|dof| {
            let active =
                self.dofmap
                    .active(node.index() * DOF_PER_NODE + dof as usize)? as usize;
            let [(reduced, 1.0)] = self.reducer.t_rows[active].as_slice() else {
                return None;
            };
            (self.reducer.free_dof_of(*reduced) == Some(active)).then_some(*reduced)
        });
        let [Some(i), Some(j), Some(k)] = indices else {
            return Err(SolveError::InvalidInput(format!(
                "節点{}のUx・Uy・Rzが独立自由度ではありません",
                node.0
            )));
        };
        let indices = [i, j, k];
        let mut result = [[0.0; 3]; 3];
        for (column, load_index) in indices.into_iter().enumerate() {
            let mut load = vec![0.0; self.reducer.n_indep];
            load[load_index] = 1.0;
            let displacement = self.reference_stiffness.solver.solve(&load)?;
            for (row, index) in indices.into_iter().enumerate() {
                result[row][column] = displacement[index];
            }
        }
        Ok(result)
    }

    /// 準備済みの基準剛性の分解を再利用し、指定数の固有モードを返す。
    pub fn eigen(&self, n_modes: usize) -> Result<ModalResult, SolveError> {
        eigen::solve_eigen_with_solver(
            self.model,
            &self.dofmap,
            &self.reducer,
            n_modes,
            self.reference_stiffness.solver.as_ref(),
        )
    }

    /// 複数の荷重ケースを一括で解く。固定剛性は採用条件が一致するケースで共有する。
    ///
    /// 並列度設定（[`sepika_math::parallelism`]）が並列（`Auto`/`Threads`）の
    /// 場合は荷重ケース単位に rayon で並列実行する。各ケースの計算はケース間で
    /// 可変状態を共有しない（`&self` のみ）ため実行順に依存せず、結果の順序は
    /// 入力 `lcs` の順で固定される。`Deterministic`（既定）では
    /// 逐次実行し、`linear_static` を順に呼んだ場合とビット一致する。
    pub fn linear_static_batch(&self, lcs: &[LoadCaseId]) -> Vec<Result<StaticOnce, SolveError>> {
        self.run_batch(lcs, |lc| self.linear_static(*lc))
    }

    /// バッチ API の共通経路。並列設定時は項目単位に rayon で並列実行する。
    fn run_batch<T: Sync, R: Send>(
        &self,
        items: &[T],
        f: impl Fn(&T) -> R + Send + Sync,
    ) -> Vec<R> {
        use rayon::prelude::*;
        if sepika_math::parallelism::is_parallel() && items.len() > 1 {
            let cores = sepika_math::parallelism::effective_threads();
            let outer = items.len().min(cores);
            let inner = (cores / outer).max(1);
            if inner == 1 {
                faer::set_global_parallelism(faer::Par::Seq);
            } else {
                faer::set_global_parallelism(faer::Par::rayon(inner));
            }
            let out = sepika_math::parallelism::run(|| items.par_iter().map(f).collect());
            sepika_math::parallelism::apply_to_faer();
            out
        } else {
            items.iter().map(f).collect()
        }
    }

    /// 時刻歴応答解析（Newmark-β、減衰込み）。
    /// `record_every` は詳細記録（`ThRecording`）の間引き係数。`None` は自動決定。
    pub fn time_history(
        &self,
        wave: &GroundMotion,
        newmark: NewmarkCfg,
        damping: Damping,
        record_every: Option<usize>,
    ) -> Result<ResponseResult, sepika_math::solver::SolveError> {
        self.time_history_with_force_observer(wave, newmark, damping, record_every, None)
    }

    /// 詳細記録の間引きにかかわらず、初期点と各確定ステップの断面力を観測する。
    pub fn time_history_with_force_observer(
        &self,
        wave: &GroundMotion,
        newmark: NewmarkCfg,
        damping: Damping,
        record_every: Option<usize>,
        observer: Option<&mut crate::dynamic::timehistory::CommittedMemberForcesObserver<'_>>,
    ) -> Result<ResponseResult, sepika_math::solver::SolveError> {
        let init = vec![0.0; self.reducer.n_indep];
        crate::dynamic::timehistory::linear_time_history_with_force_observer(
            self.model,
            &self.dofmap,
            &self.reducer,
            wave,
            &newmark,
            &damping,
            &init,
            &init,
            record_every,
            observer,
        )
    }
}

#[cfg(test)]
mod tests;
