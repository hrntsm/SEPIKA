//! 準備計算の実行、結果の保持と表示ラベル。

use super::*;
use sepika_core::model::{LoadCaseKind, StoryLevelKind, StoryStructure, ZoneSource};

impl App {
    /// 現在の入力と荷重・質量設定に対応する部材判定。未実行・陳腐化・不成立では案内を返す。
    pub fn prepared_frame_analysis(
        &self,
    ) -> Result<&sepika_job::prepare::PreparedFrameAnalysis, &str> {
        match self.current_frame_preparation() {
            Some(Ok((analysis, _))) => Ok(analysis),
            Some(Err((_, reason))) => Err(reason),
            None => Err("現在の入力で準備計算を実行してください。"),
        }
    }

    pub(super) fn current_frame_preparation(&self) -> Option<&FramePreparationState> {
        if self.core.scoped.staleness.frame_preparation_stale {
            return None;
        }
        let prepared = self.core.scoped.prepared_frame_analysis.as_ref()?;
        match prepared {
            Ok((analysis, _)) => analysis.matches_load_settings(&self.core.analysis_cfg),
            Err((generation, _)) => *generation == self.input_generation(),
        }
        .then_some(prepared)
    }

    fn record_frame_preparation_failure(&mut self, reason: String) {
        self.core.scoped.prepared_frame_analysis = Some(Err((self.input_generation(), reason)));
        self.core.scoped.staleness.frame_preparation_stale = false;
    }

    pub(super) fn invalidate_frame_preparation_if_auto_load_inputs_changed(&mut self) {
        if let Some(Ok((_, sync_hash))) = &self.core.scoped.prepared_frame_analysis {
            if *sync_hash != self.compute_auto_load_sync_hash() {
                self.core.scoped.prepared_frame_analysis = None;
            }
        }
    }

    fn record_prepared_frame_analysis(&mut self) {
        let (Some(preparation), Some(sync_hash)) = (
            &self.core.scoped.auto_load_frame_preparation,
            self.core.scoped.auto_load_sync_hash,
        ) else {
            return;
        };
        match preparation.analysis(&self.core.model, &self.core.analysis_cfg) {
            Ok(analysis) => {
                self.core.scoped.prepared_frame_analysis =
                    Some(Ok((std::sync::Arc::new(analysis), sync_hash)));
                self.core.scoped.staleness.frame_preparation_stale = false;
            }
            Err(error) => self.record_frame_preparation_failure(error.to_string()),
        }
    }

    /// 準備計算を実行する（利用者が明示的に実行する入口）。
    /// FL・ΔSL の明示入力を要求し、変更した重量入力と自動荷重を一括更新する。
    /// 階生成失敗時も、階に依存しない診断・断面などの集計は継続する。
    pub fn run_preparation(&mut self) {
        self.core.scoped.last_error = None;
        self.core.scoped.last_notice = None;
        self.generate_stories_action();
        let story_error = self.core.scoped.last_error.clone();
        self.refresh_preparation(story_error.as_deref());
        if self.core.scoped.preparation.is_none() && self.core.scoped.last_error.is_some() {
            return;
        }
        if story_error.is_some() {
            self.report_info("準備計算を実行しました（階の生成に失敗したため、階を前提とする項目は算定していません）");
            return;
        }
        let msg = match self.core.scoped.preparation.as_ref() {
            Some(p) if !p.is_ready() => format!(
                "準備計算を実行しました（整合性チェック: エラー {} 件・警告 {} 件）。解析前に不備を解消してください。",
                p.diag_errors, p.diag_warnings
            ),
            Some(p) => format!(
                "準備計算を実行しました（階 {} ・剛域 {} 部材・整合性チェック警告 {} 件）",
                p.stories.len(),
                p.rigid_zone_member_count(),
                p.diag_warnings
            ),
            None => "準備計算を実行しました".to_string(),
        };
        self.report_info(msg);
    }

    /// 解析前に既存階の重量・自動荷重・準備表示を現在入力へ同期する。
    /// 階を必要とする項目は FL・ΔSL の明示入力を要求する。
    pub fn ensure_preparation(&mut self) {
        self.refresh_preparation(None);
    }

    /// 剛域の反映・荷重の同期・整合性チェックを行い、結果を集計して
    /// `self.core.scoped.preparation` へ格納する。モデルの階構成は変更しない。
    ///
    /// 割当領域の再構築は解析ジョブと同じ順で行い、GUI の表示・操作対象を解析入力と一致させる。
    fn refresh_preparation(&mut self, story_error: Option<&str>) {
        self.clear_attempt(&DiagnosticScope::Preparation);
        self.core.scoped.preparation = None;
        self.core.scoped.prepared_frame_analysis = None;
        self.core.analysis_cfg.apply_parallelism();
        let previous_error = self.core.scoped.last_error.take();
        self.sync_auto_load_cases_action();
        if let Some(reason) = self.core.scoped.last_error.clone() {
            self.run_diagnostics();
            self.record_frame_preparation_failure(reason);
            return;
        }
        self.core.scoped.last_error = previous_error;
        self.run_diagnostics();
        if let Some(reason) = story_error {
            self.record_frame_preparation_failure(reason.into());
        } else {
            self.record_prepared_frame_analysis();
        }
        match self.build_preparation_result() {
            Ok(mut result) => {
                result.notices = self.core.scoped.preparation_notices.clone();
                self.core.scoped.preparation = Some(result)
            }
            Err(error) => {
                if !matches!(self.current_frame_preparation(), Some(Err(_))) {
                    self.record_attempt(
                        DiagnosticScope::Preparation,
                        Diagnostic::new("D08002", DiagSeverity::Error, &error),
                    );
                }
                self.core.scoped.last_error = Some(error);
                return;
            }
        }
        self.core.scoped.staleness.preparation_stale = false;
        self.core.scoped.preparation_diagnostics = Some(self.preparation_section());
    }

    fn build_preparation_result(&self) -> Result<PreparationResult, String> {
        sepika_job::preparation_result::build_preparation_result(
            &self.core.model,
            &self.core.analysis_cfg,
            &self.core.scoped.generated_panels,
            self.design_seismic_period(),
            self.diagnostics_counts(),
        )
    }
}

/// 幅厚比ランク表の行（柱／梁）の表示名。
pub fn steel_member_use_label(
    u: sepika_design_jp::secondary::width_thickness::SteelMemberUse,
) -> &'static str {
    use sepika_design_jp::secondary::width_thickness::SteelMemberUse;
    match u {
        SteelMemberUse::Column => "柱",
        SteelMemberUse::Beam => "梁",
    }
}

/// 部材ランクの表示名。
pub fn member_rank_label(
    r: sepika_design_jp::secondary::holding_capacity::MemberRank,
) -> &'static str {
    use sepika_design_jp::secondary::holding_capacity::MemberRank;
    match r {
        MemberRank::FA => "FA",
        MemberRank::FB => "FB",
        MemberRank::FC => "FC",
        MemberRank::FD => "FD",
    }
}

/// 階の構造種別の表示名。
pub fn story_structure_label(s: StoryStructure) -> &'static str {
    match s {
        StoryStructure::Rc => "RC",
        StoryStructure::S => "S",
    }
}

/// 階の種別の表示名（PH の震度・地下の深さを含む）。
pub fn story_level_kind_label(k: StoryLevelKind) -> String {
    match k {
        StoryLevelKind::Normal => "一般".to_string(),
        StoryLevelKind::Penthouse { k } => format!("PH(k={:.2})", k),
        StoryLevelKind::Basement { depth_mm } => format!(
            "地下(H={:.1}m)",
            sepika_core::units::to_display::length_m(depth_mm)
        ),
    }
}

/// 荷重ケース種別の表示名（GUI 全体で共有する単一定義）。
///
/// 荷重タブの種別セレクタ・準備計算の荷重集計表・CSV レポートのすべてが
/// 本関数を用いる。
/// 訳語は標準ケース名（DL・LL(架構用)・LL(地震用)）と同じ「架構用/地震用」の
/// 区別に揃える。
pub fn load_case_kind_label(k: LoadCaseKind) -> &'static str {
    match k {
        LoadCaseKind::Dead => "固定荷重",
        LoadCaseKind::Live => "積載荷重(架構用)",
        LoadCaseKind::LiveSeismic => "積載荷重(地震用)",
        LoadCaseKind::Snow => "積雪荷重",
        LoadCaseKind::Wind => "風荷重",
        LoadCaseKind::Seismic => "地震荷重",
        LoadCaseKind::Other => "その他/未設定",
    }
}

/// 剛域の出所の表示名。
pub fn zone_source_label(s: ZoneSource) -> &'static str {
    match s {
        ZoneSource::Auto => "自動",
        ZoneSource::RequiresManual => "要手動",
        ZoneSource::Manual => "手動",
    }
}

/// 部材種別の表示名（GUI 全体で共有する単一定義）。
///
/// 準備計算の各表・終局検定ビュー・CSV レポートのすべてが本関数を用いる。
pub fn member_kind_label(k: sepika_design_jp::MemberKind) -> &'static str {
    use sepika_design_jp::MemberKind;
    match k {
        MemberKind::Column => "柱",
        MemberKind::Girder => "梁",
        MemberKind::Brace => "ブレース",
    }
}

/// 地盤種別の表示名。
pub fn soil_class_label(s: SoilClass) -> &'static str {
    match s {
        SoilClass::I => "第1種",
        SoilClass::II => "第2種",
        SoilClass::III => "第3種",
    }
}

/// 設計用固有周期の算定法の表示名。
pub fn ai_mode_label(m: AiMode) -> &'static str {
    match m {
        AiMode::Approx => "略算 T=h(0.02+0.01α)",
        AiMode::SemiPrecise => "精算(固有値解析)",
    }
}

#[cfg(test)]
mod tests {

    use super::*;
    use sepika_core::model::PropertyBasis;
    use sepika_core::section_shape::SectionShape;

    const SECTION_PERFORMANCE_HEADER: [&str; 17] = [
        "断面ID",
        "断面",
        "形状",
        "部材数",
        "D[mm]",
        "B[mm]",
        "A[mm2]",
        "Iy[mm4]",
        "Iz[mm4]",
        "J[mm4]",
        "Asy[mm2]",
        "Asz[mm2]",
        "iy[mm]",
        "iz[mm]",
        "材料",
        "E[N/mm2]",
        "未算定理由",
    ];

    fn section_app(shape: SectionShape) -> App {
        let mut model = crate::sample::portal_frame();
        let previous_material = model.sections[0].material;
        let previous_frame_use = model.sections[0].frame_use;
        model.sections[0] = shape
            .input_section(SectionId(0), "J観測断面".into())
            .unwrap();
        model.sections[0].material = previous_material;
        model.sections[0].frame_use = previous_frame_use;
        let mut app = App::default();
        assert!(app.load_model(model));
        app
    }

    fn parse_preparation_csv(csv_text: &str) -> Vec<csv::StringRecord> {
        csv::ReaderBuilder::new()
            .has_headers(false)
            .flexible(true)
            .from_reader(csv_text.as_bytes())
            .records()
            .collect::<Result<_, _>>()
            .unwrap()
    }

    fn assert_preparation_row(
        records: &[csv::StringRecord],
        header: &[&str],
        expected_cells: &[(usize, &str)],
    ) {
        let header_index = records
            .iter()
            .position(|record| record.iter().eq(header.iter().copied()))
            .unwrap_or_else(|| panic!("ヘッダが見つかりません: {header:?}"));
        let header_record = &records[header_index];
        let row = records
            .get(header_index + 1)
            .expect("ヘッダの直後にデータ行が必要です");
        assert_eq!(
            row.len(),
            header_record.len(),
            "列数が一致しません: {row:?}"
        );
        for &(index, expected) in expected_cells {
            assert_eq!(row.get(index), Some(expected), "列 {index}: {row:?}");
        }
    }

    #[test]
    fn preparation_csv_restores_free_text_and_numeric_columns() {
        const TEXT: &str = "名称,\"引用\",カンマ\n次行";

        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        app.run_preparation();
        let p = app.core.scoped.preparation.as_mut().unwrap();
        for row in &mut p.stories {
            row.name = TEXT.into();
            row.elevation = 3500.0;
            row.height = 3500.0;
        }
        for row in &mut p.seismic.as_mut().unwrap().rows {
            row.name = TEXT.into();
            row.weight = 1_000_000.0;
            row.cumulative_weight = 2_000_000.0;
            row.alpha = 0.5;
            row.ai = 1.25;
            row.ci = 0.2;
            row.qi = 3_000_000.0;
            row.pi = 4_000_000.0;
        }
        for row in &mut p.sections {
            row.name = TEXT.into();
            row.material = Some(TEXT.into());
            row.unavailable_reason = Some(TEXT.into());
            row.depth = 400.0;
            row.width = 200.0;
            row.area = Some(10_000.0);
            row.iy = Some(100_000_000.0);
        }
        for row in &mut p.width_thickness {
            row.section_name = TEXT.into();
            row.material = TEXT.into();
            row.reason = Some(TEXT.into());
            row.n_elements = 3;
            row.max_ratio = Some(12.5);
        }
        p.member_stiffness = vec![sepika_job::preparation_result::PrepMemberStiffnessRow {
            elem: ElemId(7),
            kind: sepika_design_jp::MemberKind::Girder,
            section_name: TEXT.into(),
            material: TEXT.into(),
            slab_factor: 1.25,
            wall_girder_axial_factor: 2.0,
            wall_composite: false,
            uses_weak_axis: false,
            section_area: 10_000.0,
            section_inertia: 200_000_000.0,
            effective_inertia: Some(300_000_000.0),
            effective_area: Some(12_000.0),
            flexural_inertia_mm4: Some([300_000_000.0, 400_000_000.0]),
            shear_areas_mm2: Some([5000.0, 6000.0]),
        }];
        for row in &mut p.load_cases {
            row.name = TEXT.into();
            row.n_nodal = 2;
            row.n_member = 3;
            row.sum_force = [1_000_000.0, 2_000_000.0, -3_000_000.0];
        }

        let records = parse_preparation_csv(&crate::summary::build_preparation_csv(&app));
        assert_preparation_row(
            &records,
            &[
                "階",
                "床レベル[mm]",
                "階高[mm]",
                "節点数",
                "剛床数",
                "地震用重量Wi[kN]",
                "累積ΣWj[kN]",
                "構造",
                "種別",
            ],
            &[(0, TEXT), (1, "3500"), (2, "3500")],
        );
        assert_preparation_row(
            &records,
            &[
                "階", "Wi[kN]", "ΣWj[kN]", "αi", "Ai", "Ci", "Qi[kN]", "Pi[kN]", "種別",
            ],
            &[
                (0, TEXT),
                (1, "1000.00"),
                (2, "2000.00"),
                (3, "0.5000"),
                (4, "1.2500"),
                (5, "0.20000"),
                (6, "3000.00"),
                (7, "4000.00"),
            ],
        );
        assert_preparation_row(
            &records,
            &SECTION_PERFORMANCE_HEADER,
            &[
                (1, TEXT),
                (4, "400.0"),
                (5, "200.0"),
                (6, "10000.0"),
                (7, "1.0000e8"),
                (14, TEXT),
                (16, TEXT),
            ],
        );
        assert_preparation_row(
            &records,
            &[
                "断面ID",
                "断面",
                "用途",
                "材料",
                "部材数",
                "最大幅厚比",
                "ランク",
                "未算定理由",
            ],
            &[(1, TEXT), (3, TEXT), (4, "3"), (5, "12.50"), (7, TEXT)],
        );
        assert_preparation_row(
            &records,
            &[
                "部材ID",
                "種別",
                "断面",
                "材料",
                "スラブ単独増大率",
                "壁上下梁の軸倍率",
                "曲げ軸",
                "壁梁一体断面",
                "元A[mm2]",
                "元I[mm4]",
                "実効A[mm2]",
                "実効I[mm4]",
                "総増大率",
                "局所y変位I[mm4]",
                "局所z変位I[mm4]",
                "局所y変位As[mm2]",
                "局所z変位As[mm2]",
            ],
            &[
                (0, "7"),
                (2, TEXT),
                (3, TEXT),
                (4, "1.2500"),
                (5, "2.0"),
                (8, "10000.0"),
                (9, "2.0000e8"),
                (10, "12000.0"),
                (11, "3.0000e8"),
                (12, "1.5000"),
                (13, "300000000"),
                (14, "400000000"),
                (15, "5000"),
                (16, "6000"),
            ],
        );
        assert_preparation_row(
            &records,
            &[
                "荷重ケース",
                "種別",
                "節点荷重数",
                "部材荷重数",
                "ΣFx[kN]",
                "ΣFy[kN]",
                "ΣFz[kN]",
            ],
            &[
                (0, TEXT),
                (2, "2"),
                (3, "3"),
                (4, "1000.00"),
                (5, "2000.00"),
                (6, "-3000.00"),
            ],
        );

        let p = app.core.scoped.preparation.as_mut().unwrap();
        p.seismic = None;
        p.seismic_note = Some(TEXT.into());
        let records = parse_preparation_csv(&crate::summary::build_preparation_csv(&app));
        let section = records
            .iter()
            .position(|record| record.get(0) == Some("[地震力 (Ai分布)]"))
            .unwrap();
        let row = &records[section + 1];
        assert_eq!(row.len(), 2);
        assert_eq!(row.get(0), Some("算定不可"));
        assert_eq!(row.get(1), Some(TEXT));
    }

    #[test]
    fn frame_preparation_reports_all_kinds_until_model_is_edited() {
        use sepika_core::model::{AnalysisKind, ForceRegime};
        use sepika_element::factory::FrameAnalysisMethod;

        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        assert!(app.prepared_frame_analysis().is_err());
        let mut public_model = app.core.model.clone();
        let job =
            sepika_job::prepare_model_for_analysis(&mut public_model, &app.core.analysis_cfg, None)
                .unwrap()
                .frame_preparation
                .analysis(&public_model, &app.core.analysis_cfg)
                .unwrap();
        app.run_preparation();
        let report = app.prepared_frame_analysis().unwrap();
        for (kind, expected) in [
            (None, FrameAnalysisMethod::Elastic),
            (Some(AnalysisKind::Incremental), FrameAnalysisMethod::Fiber),
            (Some(AnalysisKind::TimeHistory), FrameAnalysisMethod::Fiber),
        ] {
            let member = ElemId(0);
            let observed = report.decision(member, kind).unwrap().as_ref().unwrap();
            assert_eq!(observed.method, expected);
            assert_eq!(
                observed.method,
                job.decision(member, kind).unwrap().as_ref().unwrap().method
            );
        }

        let mut before = app.core.model.clone();
        app.core.model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        app.core.scoped.staleness.mark_edited();
        assert!(app.prepared_frame_analysis().is_err());
        app.run_preparation();
        let report = app.prepared_frame_analysis().unwrap();
        assert_eq!(
            report
                .decision(ElemId(0), None)
                .unwrap()
                .as_ref()
                .unwrap()
                .method,
            FrameAnalysisMethod::Elastic
        );
        assert_eq!(
            report
                .decision(ElemId(0), Some(AnalysisKind::Incremental))
                .unwrap()
                .as_ref()
                .unwrap()
                .method,
            FrameAnalysisMethod::ConcentratedSpring
        );
        assert_eq!(
            sepika_design_jp::MemberKind::try_of_element(
                &app.core.model.elements[0],
                &app.core.model,
            ),
            Ok(sepika_design_jp::MemberKind::Column)
        );
        let mut after = app.core.model.clone();
        after.elements[0].force_regime = before.elements[0].force_regime;
        before.seismic_weight_generation = None;
        after.seismic_weight_generation = None;
        assert!(before.eq_ignoring_dofmap(&after));
        assert!(app.core.scoped.results.is_none());
    }

    #[test]
    fn committed_mass_and_ai_settings_invalidate_only_the_frame_decision() {
        use sepika_core::model::MassMethod;
        use sepika_load::ai::SoilClass;
        use sepika_solver::statics::analysis::AiMode;

        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        app.run_linear_static(sepika_core::ids::LoadCaseId(0));
        assert!(app.core.scoped.last_error.is_none());
        assert!(app.prepared_frame_analysis().is_ok());
        let last_static = app.core.scoped.last_static.unwrap();
        let initial = app.core.analysis_cfg;
        let new_mass = AnalysisSettings {
            mass_method: MassMethod::LumpedOnly,
            ..initial
        };
        for next in [
            new_mass,
            AnalysisSettings {
                ai_mode: AiMode::SemiPrecise,
                ..initial
            },
            AnalysisSettings { z: 0.8, ..initial },
            AnalysisSettings {
                soil: SoilClass::III,
                ..initial
            },
            AnalysisSettings { c0: 0.3, ..initial },
        ] {
            app.run_preparation();
            assert!(app.prepared_frame_analysis().is_ok());
            let prepared_at = app.core.scoped.preparation.as_ref().unwrap().computed_at;
            assert!(app.commit_analysis_settings(next));
            assert_eq!(
                app.prepared_frame_analysis().err(),
                Some("現在の入力で準備計算を実行してください。")
            );
            assert_eq!(
                app.core.scoped.preparation.as_ref().unwrap().computed_at,
                prepared_at
            );
            assert!(!app.core.scoped.staleness.preparation_stale);
            assert_eq!(app.core.scoped.last_static, Some(last_static));
            assert!(app.core.scoped.results.is_some());
            assert!(app.commit_analysis_settings(initial));
        }
        app.run_preparation();
        assert!(app.commit_analysis_settings(AnalysisSettings {
            th_damping: 0.04,
            ..initial
        }));
        assert!(app.prepared_frame_analysis().is_ok());
        assert!(app.commit_analysis_settings(new_mass));
        app.run_preparation();
        assert!(app.prepared_frame_analysis().is_ok());
        assert_eq!(app.core.model.mass_method, MassMethod::LumpedOnly);
    }

    #[test]
    fn 旧剛床の所属重複では再試行でも解析を停止して入力を保つ() {
        use sepika_core::ids::{NodeId, StoryId};
        use sepika_core::model::Constraint;

        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        for (i, slaves) in [vec![NodeId(2), NodeId(3)], vec![NodeId(3)]]
            .into_iter()
            .enumerate()
        {
            let mut master = model.nodes[2 + i].clone();
            master.id = NodeId(model.nodes.len() as u32);
            model
                .constraints
                .push(Constraint::rigid_diaphragm(StoryId(1), master.id, slaves));
            model.nodes.push(master);
        }
        assert!(app.load_model(model));
        for _ in 0..2 {
            app.ensure_preparation();
            let error = app.core.scoped.last_error.as_deref().unwrap();
            assert!(
                error.contains("剛床 1 と 2 で節点 N3 の所属が重複"),
                "{error}"
            );
            assert!(app.prepared_frame_analysis().is_err());
            assert!(app.core.scoped.preparation.is_none());
            assert_eq!(app.core.model.constraints.len(), 2);
            assert!(app.core.model.generated_masters.is_empty());
            assert!(app.core.model.seismic_weight_generation.is_none());
        }
    }

    #[test]
    fn first_analysis_preparation_reports_weight_failure_even_without_generation_record() {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.load_cases[0].member[0].kind = sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 100.0,
            w2: -100.0,
        };
        assert!(app.load_model(model));
        assert!(app.core.model.seismic_weight_generation.is_none());
        let mut public_input = app.core.model.clone();
        let report =
            sepika_job::prepare_model_for_analysis(&mut public_input, &app.core.analysis_cfg, None)
                .unwrap();
        assert!(public_input.seismic_weight_generation.is_none());
        let reason = report
            .frame_preparation
            .analysis(&public_input, &app.core.analysis_cfg)
            .err()
            .expect("重量生成の失敗は方式判定を許可しない")
            .to_string();
        assert!(reason.contains("節点 3 の質量相当重量が -"), "{reason}");
        for _ in 0..2 {
            app.ensure_preparation();
            assert_eq!(app.prepared_frame_analysis().err(), Some(reason.as_str()));
            assert!(app.core.scoped.last_error.is_none());
            assert!(app.core.model.seismic_weight_generation.is_none());
        }
        assert!(app.core.scoped.preparation.is_some());
        let path = std::env::temp_dir().join(format!("sepika-2041-{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        let mut reopened = App::default();
        reopened.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(reopened.core.scoped.last_error.is_none());
        assert!(reopened.core.scoped.preparation.is_some());
        assert!(reopened.core.model.seismic_weight_generation.is_none());
        assert_eq!(
            reopened.prepared_frame_analysis().err(),
            Some("現在の入力で準備計算を実行してください。")
        );
        reopened.ensure_preparation();
        assert_eq!(
            reopened.prepared_frame_analysis().err(),
            Some(reason.as_str())
        );
        let previous = reopened.core.log.entries.len();
        reopened.generate_stories_action();
        let entries = &reopened.core.log.entries[previous..];
        let error = reopened.core.scoped.last_error.as_deref().unwrap();
        assert!(error.contains("節点 3 の質量相当重量が -"), "{error}");
        assert_eq!(
            entries
                .iter()
                .filter(|entry| entry.level == LogLevel::Error)
                .count(),
            1
        );
        for name in [EX_CASE_NAME, EY_CASE_NAME] {
            assert!(entries.iter().any(|entry| entry.level == LogLevel::Notice
                && entry.message.contains(name)
                && entry.message.contains("節点 3 の質量相当重量が -")));
        }
    }

    #[test]
    fn stored_preparation_restores_legacy_wall_girder_stiffness_row() {
        let stored = serde_json::json!({
            "elem": 7,
            "kind": sepika_design_jp::MemberKind::Girder,
            "section_name": "G1",
            "material": "Fc24",
            "slab_factor": 1.0,
            "wall_girder_factor": 100.0,
            "section_area": 280_000.0,
            "section_iy": 11_400_000_000.0,
            "effective_iy": 1_140_000_000_000.0,
            "effective_area": 28_000_000.0
        });
        let packed = rmp_serde::to_vec_named(&stored).unwrap();
        let mut row: sepika_job::preparation_result::PrepMemberStiffnessRow =
            rmp_serde::from_slice(&packed).unwrap();
        assert_eq!(row.elem, ElemId(7));
        assert_eq!(row.wall_girder_axial_factor, 100.0);
        assert_eq!(row.section_inertia, 11_400_000_000.0);
        assert_eq!(row.effective_inertia, Some(1_140_000_000_000.0));
        assert_eq!(row.inertia_label(), "Iy");
        assert!(!row.wall_composite);
        assert_eq!(row.inertia_ratio(), Some(100.0));
        row.effective_inertia = None;
        assert_eq!(row.inertia_ratio(), None);
        row.effective_inertia = Some(10.0);
        row.section_inertia = 0.0;
        assert_eq!(row.inertia_ratio(), None);
    }

    #[test]
    fn preparation_and_report_use_current_shape_j_and_preserve_supplied_j() {
        let mut app = section_app(SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(30.0),
        });
        app.core.model.sections[0].j = 999_000_000.0;
        app.run_preparation();
        let row = &app.core.scoped.preparation.as_ref().unwrap().sections[0];
        assert!((row.j.unwrap() - 453_213_215.442_827_4).abs() < 1e-6);
        assert_eq!(app.core.model.sections[0].j, 999_000_000.0);
        let csv = crate::summary::build_preparation_csv(&app);
        let records = parse_preparation_csv(&csv);
        assert_preparation_row(
            &records,
            &SECTION_PERFORMANCE_HEADER,
            &[(1, "J観測断面"), (9, "4.5321e8")],
        );
        app.core.model.sections[0].property_basis.j = PropertyBasis::Supplied;
        app.run_preparation();
        assert_eq!(
            app.core.scoped.preparation.as_ref().unwrap().sections[0].j,
            Some(999_000_000.0)
        );
    }

    #[test]
    fn pending_j_keeps_geometry_weight_and_explicit_unavailable_values() {
        let mut app = section_app(SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(6.0),
        });
        assert_eq!(
            app.core.model.sections[0].property_basis.j,
            PropertyBasis::PendingShape
        );
        app.core.model.sections[0].j = 987.0;
        app.run_preparation();
        let prep = app
            .core
            .scoped
            .preparation
            .as_ref()
            .expect("J未算定でも準備結果を保持する");
        let section = &prep.sections[0];
        assert!(section.area.unwrap() > 0.0);
        assert!(section.iy.unwrap() > 0.0);
        assert!(section.iz.unwrap() > 0.0);
        assert_eq!(section.j, None);
        assert!(section.unavailable_reason.is_some());
        assert!(prep.summary.total_seismic_weight > 0.0);
        assert!(prep
            .member_stiffness
            .iter()
            .all(|row| row.section_name != "J観測断面"));
        let json = serde_json::to_value(section).unwrap();
        assert!(json["j"].is_null());
        let csv = crate::summary::build_preparation_csv(&app);
        let records = parse_preparation_csv(&csv);
        assert_preparation_row(
            &records,
            &SECTION_PERFORMANCE_HEADER,
            &[(1, "J観測断面"), (9, "未算定")],
        );
    }

    #[test]
    fn preparation_mixed_structure_period_counts_only_height_above_ground() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        let template = app.core.model.stories[1].clone();
        app.core.model.stories.truncate(1);
        app.core.model.stories[0].elevation = Some(-9000.0);
        app.core.model.nodes[0].coord[2] = -9000.0;
        app.core.model.constraints.clear();
        for (i, elevation) in [-6000.0, -3000.0, 15000.0, 30000.0].into_iter().enumerate() {
            let mut story = template.clone();
            story.id = sepika_core::ids::StoryId((i + 1) as u32);
            story.name = format!("floor{i}");
            story.elevation = Some(elevation);
            story.seismic_weight = Some(100_000.0);
            story.structure = if i == 2 {
                sepika_core::model::StoryStructure::S
            } else {
                sepika_core::model::StoryStructure::Rc
            };
            if i < 2 {
                story.level_kind = sepika_core::model::StoryLevelKind::Basement {
                    depth_mm: -elevation,
                };
            }
            app.core.model.stories.push(story);
        }
        assert!((app.design_seismic_period().unwrap() - 0.75).abs() < 1e-12);
        let result = app.build_preparation_result().unwrap();
        assert!(result.seismic.is_none());
        let note = result.seismic_note;
        assert!(note.unwrap().contains("現在入力と一致しません"));
    }
}
