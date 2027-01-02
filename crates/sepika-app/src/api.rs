//! 入力、編集コマンド、表示に使う型と参照操作。

pub mod geometry {
    pub use sepika_core::adjacency::NodeAdjacency;
    pub use sepika_core::face_distance::girder_column_faces;
    pub use sepika_core::frame::{build_frame, Frame, FrameTarget};
    pub use sepika_core::frame_gen::{
        frame_model, space_grid, BaseSupport, FrameSpec, GridLine, SpaceGrid,
    };
    pub mod polygon {
        pub use sepika_core::geom::polygon::{
            area, bounding_box, centroid, triangulate_simple, DEGENERATE_AREA_REL,
        };
    }
    pub mod vec3 {
        pub use sepika_core::geom::vec3::{
            add, cross, dist, dot, lerp, midpoint, scale, sub, unit, unit_from,
        };
    }
    pub use sepika_core::panel_zone::{panel_beam_half_extent, panel_face_distances_at};
    pub use sepika_core::structure_kind::member_structure_kind;
    pub use sepika_core::wall_expand::{with_wall_elements, with_wall_index};
}
pub mod model {
    pub use sepika_core::diagnostic::DiagSeverity;
    pub use sepika_core::dof::{structural_nodes, Dof, Dof6Mask};
    pub use sepika_core::error::RebarGeometryError;
    pub use sepika_core::material_grade::{
        material_presets, material_strength_factor_steel, steel_grade_base, MaterialPreset,
    };
    pub use sepika_core::model::{
        default_story_name, perimeter_slabs, section_key_taken, standard_seismic_case_axis,
        AdditionalWall, AnalysisKind, AnchorBolts, AreaLoad, AttachmentPosition, AuxiliaryLevel,
        AxisGroupKind, AxisSource, BaseSpringSource, BaseSprings, BeamDirection, BeamLayout,
        BeamSupport, BoxShearArea, BraceJoints, BraceShape, ColumnBaseKind, ColumnBaseSpec,
        ColumnEndSupports, Constraint, DamperDef, DamperKind, DamperProps, DamperSpec,
        DistributionMethod, EdgeContinuity, EdgePlan, EdgeShape, EdgeSlab, EdgeSupport, EdgeTip,
        ElasticMember, ElementData, ElementKind, EndCandidate, EndCondition, EndSupport,
        FireproofKind, FixedSlabReinforcement, FloorGroup, FloorLoadSet, ForceRegime, Foundation,
        FoundationKind, Foundations, FrameConnection, FrameSectionUse, FrameSegment, FrameTopology,
        GirderTorsionMode, GravityCenter, HighStrengthBolt, HysteresisModel, IrregularitySettings,
        KBraceWeightRule, LoadCase, LoadCaseKind, LoadCfg, LoadPosition, LoadPurpose, LocalAxis,
        LumpedSkeletonInterval, LumpedVibrationDim, LumpedVibrationDir, MassMethod, Material,
        MaterialCategory, MaterialLink, MaterialPlan, MaterialRule, MaterialScope, MemberBase,
        MemberLoad, MemberLoadExtent, MemberLoadKind, MemberPosition, MiscWallBending, Model,
        MultiOpeningMode, NodalLoad, OneWayDir, OpeningBar, OpeningLayout, OpeningReinforcement,
        PanelZoneMode, PerimeterMode, PerimeterSlab, PlateAssignment, PostDesignInput,
        PostDistance, PostLateralLoad, PropertyBasis, RcBeamReference, RcBrittleMember,
        RcBrittleSelection, RcColumnRankMethod, RcColumnShearMethod, RcCutoffLengths,
        RcFrameShearArea, RcFrameStiffness, RcWallShearMethod, RcWingShearMethod,
        SecondaryBeamBoltConnection, SecondaryLineWeight, SecondaryMember, SecondaryMemberAnchor,
        SecondaryMemberEnds, SecondaryMemberKind, SecondaryParent, Section, SectionBase, Slab,
        SlabAttachment, SlabBars, SlabDatum, SlabPlate, SlabSpanBasis, SlabStraightBar,
        SlabTopReinforcement, SlabUsage, SlitStiffness, StandardFloorLoad, SteelDesignAttr,
        SteelShearCombination, Story, StoryLevelKind, StoryPlan, StoryStructure, SupportMemberId,
        SupportSpec, VibrationThDir, WallAlignment, WallDiagram, WallDlSupport, WallLayout,
        WallOpening, WallPlate, WallShearAreaMethod, WallSideColumnIndex, WallSlit,
        WallStiffnessBasis, WeightAssignment, WeightComponent, WeightScope, WeightSettings,
        WeightValue, ZoneSource, EX_CASE_NAME, EY_CASE_NAME, RC_COLUMN_SPRING_LABEL,
        STEEL_NM_END_SPRING_LABEL,
    };
    pub use sepika_core::model::{
        GirderEnd, GirderEndProfile, MemberSplices, ProfileAlignment, ProfileLength,
        ResolvedGirderEnd, SectionSplice, SpliceOrigin, SplicePosition,
    };
    pub use sepika_core::model::{LayoutRule, StoryLinkItem};
    pub use sepika_core::section_shape::face_geometry::{
        Primitive as SectionPrimitive, SectionGeometry,
    };
    pub use sepika_core::section_shape::{
        BeamStirrup, CircleColumnHoop, CircleColumnHoopKind, RcBeamRebar, RcCircleColumnRebar,
        RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape, StandardRebar, WallBar,
        WallBars,
    };
}
pub mod ids {
    pub use sepika_core::ids::{
        ElemId, FloorPlateAssignmentRegionId, FloorRegionId, LoadCaseId, LumpedVibrationCaseId,
        MaterialId, NodeId, SecondaryMemberId, SectionId, SlabId, StoryId, VibrationCaseId,
        WallPlateAssignmentRegionId, WallPlateId, WallRegionId,
    };
}
pub mod units {
    pub use sepika_core::units::{ConcreteClass, STEEL_MASS_DENSITY_TON_MM3};
    pub mod to_display {
        pub use sepika_core::units::to_display::{
            area_cm2, area_load_kn_per_m2, area_load_n_per_m2, area_m2, force_kn, inertia_cm4,
            length_m, mass_density_t_per_m3, moment_kn_m, moment_kn_m_per_m, percent,
            rotation_mrad, stiffness_kn_per_mm, unit_weight_kn_per_m3, viscous_c0_kn, volume_m3,
        };
    }
    pub mod to_internal {
        pub use sepika_core::units::to_internal::{
            area_load_kn_per_m2, area_load_n_per_m2, force_kn, length_m, mass_density_g_per_cm3,
            percent, stiffness_kn_per_mm, viscous_c0_kn,
        };
    }
}
pub mod design {
    pub use sepika_design_jp::design_load::LoadDuration;
    pub use sepika_design_jp::floor::BeamCheckTarget;
    pub use sepika_design_jp::floor_bolt::BeamBoltResult;
    pub use sepika_design_jp::joint_wiring::{JointCheck, RC_JOINT_MIN_ALPHA};
    pub use sepika_design_jp::secondary::holding_capacity::{FrameType, MemberRank};
    pub use sepika_design_jp::secondary::rc_column_cutoff::RcColumnCutoffLayout;
    pub use sepika_design_jp::secondary::story_metrics::opening_piers;
    pub use sepika_design_jp::steel::column_beam::{ColumnBeamRoute, ColumnBeamSettings};
    pub use sepika_design_jp::steel::limits::SteelLimitCriteria;
    pub use sepika_design_jp::steel::{is_steel_girder, is_symmetric_h_column};
    pub use sepika_design_jp::steel_route_two::PositionCheck;
    pub use sepika_design_jp::ultimate::{
        RcBeamBondLayout, RcBondAdoption, RcSecondLayerBar, RcSecondLayerCutoff,
        RcUltimateBeamHingeShear, RcUltimateBeamThroughBondCheck, RcUltimateBondMomentDistribution,
        RcUltimateBondPlacement, UltimateCheck, UltimateDemandMode,
    };
    pub use sepika_design_jp::wall_check::{WallCheck, WallCheckSummary, WallSafetyRoute};
    pub use sepika_design_jp::{
        CheckComponent, CheckKind, CheckOutcome, CheckRatioFilter, MemberKind, QdMethod,
        RcColumnDuctilityAdvisory, RcColumnDuctilityApplicability, RcColumnDuctilityComparison,
        SteelCompressionMethod, MEMBER_TORSION_CHECK_SCOPE,
    };
    pub use sepika_job::holding::confirmation::{
        BondLayerInput, CheckFinding, ConfirmedCheck, RcColumnConfirmation, RcColumnHinges,
        RcColumnLocalDirection,
    };
    pub use sepika_job::holding::points::OtherCollapseScope;
}
pub mod edit {
    pub use sepika_edit::grid_member::{beam_command, SnapPoint};
    pub use sepika_edit::{
        AddCatalogSection, AddDamper, AddDamperDef, AddMaterial, AddMember, AddNode,
        AddSectionShape, AddStory, ApplySlabSpec, AssignSlabToFloorPlateRegion,
        AssignWallPlateToRegion, CompositeCommand, CopyDetail, CopyMode, CopyModes, CopyNotice,
        CopyStory, CopyStoryReport, CopyTargets, DeleteCombination, DeleteMaterial, DeleteMember,
        DeleteMemberLoad, DeleteNodalLoad, DeleteNode, DeleteSecondaryMember, DeleteSection,
        DeleteSlab, DeleteStory, DeleteWallPlate, DetectPlacementRegions,
        DuplicateSectionForMember, EditCatalogSection, EditCommand, EditGirderRun, EditLevels,
        EditManualLoad, EditSectionShape, IdChange, ImportMaterial, LevelScope, LevelValue,
        LoadEditTarget, ManualLoadInput, MaterialField, MemberLoadDirection, MemberLoading,
        PlaceSecondaryMember, RemoveDamperDef, RemoveSteelDesignAttr, RenameAxis,
        ResetSectionShearArea, RunLength, SectionField, SectionMaterialRole, SetBoxShearArea,
        SetColumnBases, SetColumnFinishAreaWeight, SetCombinationDisplayOnly, SetCombinationTerms,
        SetDamperProps, SetElasticMembers, SetElementSection, SetFixedSlabReinforcement,
        SetFloorLoadSet, SetFloorPlateRegionNoPlate, SetFloorRegionName, SetFoundations,
        SetFrameConnections, SetGirderTorsion, SetIrregularity, SetLoadCaseKind, SetLoadCaseName,
        SetLoadCfg, SetLumpedSkeletonIntervals, SetMaterialCategory, SetMaterialField,
        SetMaterialName, SetMaterialPlan, SetMemberEndOffsets, SetMemberEndSections,
        SetMemberForceRegime, SetMemberHysteresis, SetMemberHysteresisTh,
        SetMemberRcBeamLongShearCracking, SetMemberRcBeamReference, SetMemberRigidZone,
        SetMultiOpeningMode, SetNodalLoad, SetNodeCoord, SetNodeRestraint, SetNodeSupportSpring,
        SetPanelOverrides, SetPanelZoneMode, SetPostDesignInput, SetPostGravityEndShares,
        SetRcColumnRankMethod, SetRcColumnShearMethod, SetRcFrameStiffness, SetRcMemberCutoff,
        SetRcWingShearMethod, SetRigidZones, SetSecondaryBeamBolts,
        SetSecondaryBeamLateralBracingExclusions, SetSecondaryLineWeights,
        SetSecondaryMemberEndSupport, SetSecondaryMemberSection, SetSectionField,
        SetSectionMaterial, SetSectionName, SetSectionSurfaceRadius, SetSlabAttachment,
        SetSlabDatum, SetSlabLoads, SetSlabOneWay, SetSlabPlacement, SetSlabSection,
        SetSlabTopReinforcement, SetSlabUsage, SetSlitFactors, SetStandardFloorLoad,
        SetSteelDesignAttr, SetSteelShearCombination, SetStoryFireproof, SetStoryLevel,
        SetStoryLevelKind, SetStoryWeight, SetUltimateGravityCombination, SetWallInput,
        SetWallPlateAttrs, SetWallPlateRegionNoPlate, SetWallPlateSection, SetWallShearAreaMethod,
        SetWeightSettings, SharedSection, StoryAttributes, StoryScope, StorySectionEdit,
        StoryTransfer, UnsetFloorPlateRegion, UnsetWallPlateRegion, UpdateDamperDef,
    };
    pub use sepika_edit::{AxisFollowers, LayoutEdit};
    pub use sepika_edit::{EditBeamLayout, SetEdgeSlabs};
    pub use sepika_edit::{EditFrameMembers, PlacementDirection};
    pub use sepika_edit::{SetBraceJoints, SetGirderProfiles, SetMemberSplices, SetSectionSplices};
}
pub mod analysis {
    pub use crate::envelope::LinearPreview;
    pub use sepika_design_jp::secondary::holding_capacity::design_unavailable_at;
    pub use sepika_element::behavior::{
        FiberSectionState, FiberStateSample, FiberYieldState, RcBeamEndState,
    };
    pub use sepika_element::factory::{AnalysisHingeModel, FrameAnalysisMethod, HingeView};
    pub use sepika_element::frame::beam::{is_elastic_wall_girder, MemberForces};
    pub use sepika_element::springs::damper::DamperCharacteristic;
    pub use sepika_element::transform::LocalFrame;
    pub use sepika_job::preparation_result::PreparationResult;
    pub use sepika_job::prepare::modeling::{
        adopted_hysteresis, element_class, flexible_span, wall_model, wall_plate_classes,
        AdoptedHysteresis, ModelClass,
    };
    pub use sepika_job::prepare::{PreparedFrameAnalysis, PreparedFrameIssue, PreparedFrameMethod};
    pub use sepika_job::segment_analysis::{
        EdgeAction, FloorAction, GravityBasis, GravitySource, GravityTrace, TransferTarget,
    };
    pub use sepika_job::settings::{AnalysisSettings, SoilClass, ThDampingModel, ThDir};
    pub use sepika_section::mn_surface::{MThetaCurves, MnSurface, StrengthParams, YieldModelKind};
    pub use sepika_solver::dynamic::damping::StiffnessKind;
    pub use sepika_solver::dynamic::lumped_mass::{
        LumpedMassResult, LumpedMassType, LumpedStiffnessSource, StickDim, StickResponse,
        StoryFitMethod, ThirdStiffness,
    };
    pub use sepika_solver::dynamic::timehistory::NewmarkMethod;
    pub use sepika_solver::dynamic::timehistory::{
        member_axis_endpoints, HistoryChannel, MemberAxisEndpoints, ResponseResult, ThRecording,
    };
    pub use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    pub use sepika_solver::nonlinear::pushover::{
        brittle_index, DuctilityMethod, EndHinge, HingeLevel, MechanismType, MemberStepState,
        PushoverResult, PushoverSign,
    };
    pub use sepika_solver::statics::analysis::{AiMode, SeismicDir};
    pub use sepika_solver::statics::linear::StaticOnce;
}
pub mod catalog {
    pub use sepika_section::catalog::{entries_in, families, to_section, CatalogShape};
}
