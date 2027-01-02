use faer::sparse::SparseColMat;
use sepika_core::dof::{Dof, DofMap, DOF_PER_NODE};
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{ElementData, ElementKind, MemberLoad, Model};
use sepika_element::behavior::{LocalVec, MassOption};
use sepika_element::factory::build_behavior;
use sepika_element::frame::eccentric::transform_nodal_load;
use sepika_element::frame::member_load::{consistent_load_local, SpanLoadTransfer};
use sepika_element::transform::LocalFrame;
use sepika_math::solver::SolveError;
use sepika_math::sparse::{assemble_csc, Triplet};

/// `model` は `Model::validate_local_frames` 済みを前提とする。
pub fn assemble_global_k(model: &Model, dofmap: &DofMap) -> SparseColMat<usize, f64> {
    let ctx = sepika_element::behavior::Ctx { model };
    let mut all_triplets = Vec::new();

    for elem in &model.elements {
        let behavior = build_behavior(elem, model);
        let gdofs = behavior.global_dofs(dofmap);
        let k_local = behavior.tangent_stiffness(&ctx);
        let triplets = k_local.to_triplets(&gdofs);
        all_triplets.extend(triplets);
    }

    add_support_spring_diag(model, dofmap, &mut all_triplets);

    assemble_csc(dofmap.n_active(), all_triplets)
}

/// 支点ばね（`Node::support_spring`）の有効項を `(active DOF 番号, ばね剛性 k)` の
/// 列で列挙する。値 0・`restraint` で固定されている自由度・不活性の項は含まない。
pub fn support_spring_terms(model: &Model, dofmap: &DofMap) -> Vec<(usize, f64)> {
    let mut terms = Vec::new();
    for (ni, node) in model.nodes.iter().enumerate() {
        let Some(spring) = node.support_spring else {
            continue;
        };
        for (d, &k) in spring.iter().enumerate() {
            if k == 0.0 {
                continue;
            }
            let dof = match d {
                0 => Dof::Ux,
                1 => Dof::Uy,
                2 => Dof::Uz,
                3 => Dof::Rx,
                4 => Dof::Ry,
                _ => Dof::Rz,
            };
            if node.restraint.is_fixed(dof) {
                continue;
            }
            let g = ni * DOF_PER_NODE + d;
            if let Some(active) = dofmap.active(g) {
                terms.push((active as usize, k));
            }
        }
    }
    terms
}

/// 支点ばね（`Node::support_spring`）を全体剛性行列の対角へ加算する。
pub fn add_support_spring_diag(model: &Model, dofmap: &DofMap, triplets: &mut Vec<Triplet>) {
    for (active, k) in support_spring_terms(model, dofmap) {
        triplets.push(Triplet {
            row: active,
            col: active,
            val: k,
        });
    }
}

/// 部材荷重方向・壁属性の参照・断面適用条件・質量入力・明示パネル剛性・弾性梁の E/G を生成前に検証する。
fn validate_global_mass_inputs(model: &Model) -> Result<(), sepika_math::solver::SolveError> {
    sepika_core::panel_zone::validate_panel_connection_offsets(model)
        .map_err(sepika_math::solver::SolveError::InvalidInput)?;
    validate_mass_inputs(model, true)?;
    for elem in model
        .elements
        .iter()
        .filter(|elem| matches!(elem.kind, ElementKind::Brace))
    {
        if let Some(reason) = sepika_element::factory::elastic_stiffness_input_issue(elem, model) {
            return Err(sepika_math::solver::SolveError::InvalidInput(reason));
        }
    }
    Ok(())
}

fn validate_mass_inputs(
    model: &Model,
    uses_element_frames: bool,
) -> Result<(), sepika_math::solver::SolveError> {
    model
        .validate_wall_attr_refs()
        .map_err(|e| sepika_math::solver::SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_member_load_directions()
        .map_err(sepika_math::solver::SolveError::InvalidInput)?;
    model
        .validate_rc_section_usage()
        .map_err(|e| sepika_math::solver::SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_secondary_section_usage()
        .map_err(|e| sepika_math::solver::SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_damper_mass_placement()
        .map_err(sepika_math::solver::SolveError::InvalidInput)?;
    model
        .validate_wall_weight_generation()
        .map_err(sepika_math::solver::SolveError::InvalidInput)?;
    model
        .check_frame_analysis()
        .map_err(sepika_math::solver::SolveError::InvalidInput)?;
    if uses_element_frames {
        model
            .validate_local_frames()
            .map_err(sepika_math::solver::SolveError::InvalidInput)?;
    }
    if model.mass_method != sepika_core::model::MassMethod::LumpedOnly {
        for elem in &model.elements {
            if model.uses_damper_total_weight(elem) {
                continue;
            }
            if matches!(
                elem.kind,
                ElementKind::Wall | ElementKind::Beam | ElementKind::Brace
            ) {
                model
                    .analysis_element_mass_properties(elem)
                    .map_err(|reason| {
                        sepika_math::solver::SolveError::InvalidInput(format!(
                            "要素 ID {} の質量特性: {reason}",
                            elem.id.0
                        ))
                    })?;
            }
        }
    }
    for panel in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::PanelZone)
    {
        if let Some(node) = panel.nodes.first() {
            sepika_core::panel_zone::resolve_explicit_panel_joint(model, *node, &model.elements)
                .map_err(|reason| {
                    sepika_math::solver::SolveError::InvalidInput(reason.to_string())
                })?;
        }
    }
    for elem in model.elements.iter().filter(|elem| {
        elem.kind.is_primary_frame_support()
            || matches!(elem.kind, ElementKind::Brace)
                && model.mass_method != sepika_core::model::MassMethod::LumpedOnly
                && !model.uses_damper_total_weight(elem)
    }) {
        if elem.kind.is_primary_frame_support() {
            let issue = sepika_element::factory::elastic_stiffness_input_issue(elem, model);
            if let Some(reason) = issue {
                return Err(sepika_math::solver::SolveError::InvalidInput(reason));
            }
        } else {
            sepika_element::frame::truss::TrussElement::try_new(elem, model)
                .map_err(sepika_math::solver::SolveError::InvalidInput)?;
        }
    }
    Ok(())
}

/// 全体質量行列を組み立てる。
/// 質量源は「部材密度による要素質量」と「節点集中質量（`Node::mass`）」の 2 つで、
/// どちらを算入するかはモデルの質量方式（`Model::mass_method`）に従う。
/// 要素の共通質量特性・ダンパー入力・配置・生成質量が不正なら `InvalidInput` を返す。
pub fn assemble_global_m(
    model: &Model,
    dofmap: &DofMap,
    opt: MassOption,
) -> Result<SparseColMat<usize, f64>, SolveError> {
    validate_wall_mass(model, "質量行列組立", opt)?;
    validate_mass_inputs(
        model,
        model.mass_method != sepika_core::model::MassMethod::LumpedOnly,
    )?;
    assemble_validated_mass(&ValidatedMassAssembly { model, opt }, dofmap)
}

fn validate_wall_mass(model: &Model, analysis: &str, opt: MassOption) -> Result<(), SolveError> {
    sepika_element::factory::ensure_wall_side_column_analysis(model, None, analysis, Some(opt))
        .map_err(SolveError::InvalidInput)
}

pub(crate) struct ValidatedMassAssembly<'a> {
    model: &'a Model,
    opt: MassOption,
}

impl<'a> ValidatedMassAssembly<'a> {
    /// 固有値解析・線形時刻歴解析の入力を検証し、一貫質量の組み立て条件を返す。
    pub(crate) fn for_linear_dynamics(
        model: &'a Model,
        analysis: &str,
    ) -> Result<Self, SolveError> {
        model
            .validate_load_case_ids()
            .map_err(SolveError::InvalidInput)?;
        let opt = MassOption::Consistent;
        validate_wall_mass(model, analysis, opt)?;
        validate_global_mass_inputs(model)?;
        Ok(Self { model, opt })
    }

    pub(crate) fn model(&self) -> &'a Model {
        self.model
    }
}

pub(crate) struct NonlinearTimeHistoryMassInputs<'a>(&'a Model);

impl<'a> NonlinearTimeHistoryMassInputs<'a> {
    /// 非線形要素の準備前に荷重ケースと質量・剛性の共通入力を検証する。
    pub(crate) fn check(model: &'a Model) -> Result<Self, SolveError> {
        model
            .validate_load_case_ids()
            .map_err(SolveError::InvalidInput)?;
        validate_global_mass_inputs(model)?;
        Ok(Self(model))
    }

    /// 要素の準備後に壁側柱の質量適用条件を検証する。
    pub(crate) fn for_assembly(self) -> Result<ValidatedMassAssembly<'a>, SolveError> {
        let model = self.0;
        let opt = MassOption::Consistent;
        validate_wall_mass(model, "質量行列組立", opt)?;
        Ok(ValidatedMassAssembly { model, opt })
    }
}

/// 入力検証済みの条件で質量行列を組み立て、要素質量の算定失敗は `InvalidInput` で返す。
pub(crate) fn assemble_validated_mass(
    mass: &ValidatedMassAssembly<'_>,
    dofmap: &DofMap,
) -> Result<SparseColMat<usize, f64>, SolveError> {
    let model = mass.model;
    let opt = mass.opt;
    let mut all_triplets = Vec::new();
    if model.mass_method != sepika_core::model::MassMethod::LumpedOnly {
        for elem in &model.elements {
            if model.uses_damper_total_weight(elem) {
                continue;
            }
            let behavior = build_behavior(elem, model);
            let gdofs = behavior.global_dofs(dofmap);
            let m_local = behavior.try_mass_matrix(opt).map_err(|reason| {
                SolveError::InvalidInput(format!("質量行列組立: 要素 ID {}: {reason}", elem.id.0))
            })?;
            let triplets = m_local.to_triplets(&gdofs);
            all_triplets.extend(triplets);
        }
    }

    for (ni, node) in model.nodes.iter().enumerate() {
        if let Some(mass) = node.mass {
            for (d, &mval) in mass.iter().enumerate() {
                if mval == 0.0 {
                    continue;
                }
                let g = ni * DOF_PER_NODE + d;
                if let Some(active) = dofmap.active(g) {
                    all_triplets.push(Triplet {
                        row: active as usize,
                        col: active as usize,
                        val: mval,
                    });
                }
            }
        }
    }

    if let Some(record) = &model.seismic_weight_generation {
        let mut seen = std::collections::HashSet::new();
        for &(master, coupling_t_mm) in &record.master_coupling_t_mm {
            if !model.generated_masters.contains(&master)
                || model.node(master).is_none()
                || !seen.insert(master)
                || !coupling_t_mm.iter().all(|v| v.is_finite())
            {
                return Err(SolveError::InvalidInput(format!(
                    "代表節点 N{} の質量連成項または所属が不正です",
                    master.0
                )));
            }
            let active = |dof: Dof| dofmap.active(master.index() * DOF_PER_NODE + dof as usize);
            if let Some(rz) = active(Dof::Rz) {
                for (dof, val) in [Dof::Ux, Dof::Uy].into_iter().zip(coupling_t_mm) {
                    if let Some(i) = active(dof) {
                        for (row, col) in [(i, rz), (rz, i)] {
                            all_triplets.push(Triplet {
                                row: row as usize,
                                col: col as usize,
                                val,
                            });
                        }
                    }
                }
            }
        }
        for entry in &record.released_nodes {
            let mass_t = entry.lumped_mass_t;
            if !mass_t.is_finite()
                || mass_t < 0.
                || model.node(entry.node).is_none()
                || !seen.insert(entry.node)
            {
                return Err(SolveError::InvalidInput(format!(
                    "解除節点 N{} の水平質量または所属が不正です",
                    entry.node.0
                )));
            }
            if mass_t == 0. {
                continue;
            }
            for dof in [Dof::Ux, Dof::Uy] {
                if let Some(active) =
                    dofmap.active(entry.node.index() * DOF_PER_NODE + dof as usize)
                {
                    all_triplets.push(Triplet {
                        row: active as usize,
                        col: active as usize,
                        val: mass_t,
                    });
                }
            }
        }
    }
    Ok(assemble_csc(dofmap.n_active(), all_triplets))
}

/// `model` は `Model::validate_local_frames` 済みを前提とする。
pub fn assemble_global_f(model: &Model, dofmap: &DofMap, lc: LoadCaseId) -> Vec<f64> {
    let n_active = dofmap.n_active();
    let mut f = vec![0.0; n_active];

    if let Some(lc_data) = model.load_cases.iter().find(|l| l.id == lc) {
        for nodal_load in &lc_data.nodal {
            let ni = nodal_load.node.index();
            for d in 0..DOF_PER_NODE {
                let g = ni * DOF_PER_NODE + d;
                if let Some(active) = dofmap.active(g) {
                    f[active as usize] += nodal_load.values[d];
                }
            }
        }

        add_member_loads(model, dofmap, &lc_data.member, &mut f);
    }

    f
}

/// 部材荷重を材端へ配る方式を要素種別から決める。
/// ブレースは `StaticallyEquivalent`、他は `Consistent`。
pub(crate) fn span_load_transfer(elem: &ElementData) -> SpanLoadTransfer {
    match elem.kind {
        ElementKind::Brace => SpanLoadTransfer::StaticallyEquivalent,
        _ => SpanLoadTransfer::Consistent,
    }
}

/// 線材の局所座標系と部材長を返す（部材荷重の等価節点力・固定端内力の共通前処理）。
/// 非対象要素（[`ElementData::is_member_load_target`] 参照）・節点参照の欠落・退化長さ（<1e-9mm）
/// は `None`。
pub(crate) fn member_load_frame(model: &Model, elem: &ElementData) -> Option<(LocalFrame, f64)> {
    if !elem.is_member_load_target() {
        return None;
    }
    let [p_i, p_j] = model
        .primary_frame_axis_ends(elem)
        .unwrap_or_else(|reason| panic!("{reason}"))
        .unwrap_or([
            model.nodes.get(elem.nodes[0].index())?.coord,
            model.nodes.get(elem.nodes[1].index())?.coord,
        ]);
    let length = sepika_core::geom::vec3::dist(p_i, p_j);
    if length < 1e-9 {
        return None;
    }
    Some((
        LocalFrame::from_nodes(p_i, p_j, elem.local_axis.ref_vector)
            .unwrap_or_else(|reason| panic!("部材 ID {} の局所座標: {reason}", elem.id.0)),
        length,
    ))
}

fn equivalent_nodal_load(
    model: &Model,
    elem: &ElementData,
    loads: &[MemberLoad],
) -> Option<LocalVec> {
    let (frame, length) = member_load_frame(model, elem)?;
    let local = consistent_load_local(loads, &frame, length, span_load_transfer(elem));
    let global = frame.rotate_to_global(&local);
    Some(transform_nodal_load(elem, model, &global))
}

/// 接続節点・仕口パネルの自由度順に等価節点荷重 [N, Nmm] を返す。
/// 部材荷重を算定できない要素にも、その自由度に対応する零荷重を返す。
pub(crate) fn equivalent_nodal_load_or_zero(
    model: &Model,
    elem: &ElementData,
    loads: &[MemberLoad],
) -> LocalVec {
    equivalent_nodal_load(model, elem, loads)
        .unwrap_or_else(|| transform_nodal_load(elem, model, &[0.0; 12]))
}

fn add_member_loads(model: &Model, dofmap: &DofMap, member_loads: &[MemberLoad], f: &mut [f64]) {
    use std::collections::HashMap;

    let mut by_elem: HashMap<sepika_core::ids::ElemId, Vec<MemberLoad>> = HashMap::new();
    for ml in member_loads {
        by_elem.entry(ml.elem).or_default().push(ml.clone());
    }
    if by_elem.is_empty() {
        return;
    }

    for elem in &model.elements {
        let Some(loads) = by_elem.get(&elem.id) else {
            continue;
        };
        if !elem.is_member_load_target() {
            continue;
        }
        let behavior = build_behavior(elem, model);
        let force = if behavior.owns_frame_member_loads() {
            let response = behavior
                .frame_load_response(&vec![0.0; behavior.n_dof()], loads)
                .unwrap_or_else(|reason| panic!("部材 ID {} の等価節点荷重: {reason}", elem.id.0))
                .expect("部材荷重所有要素の線形荷重応答");
            LocalVec {
                data: response
                    .nodal_residual
                    .data
                    .iter()
                    .map(|force| -force)
                    .collect(),
            }
        } else {
            let Some(force) = equivalent_nodal_load(model, elem, loads) else {
                continue;
            };
            force
        };
        let gdofs = behavior.global_dofs(dofmap);
        assert_eq!(force.data.len(), gdofs.len(), "等価節点荷重の自由度数");
        for (&active, value) in gdofs.iter().zip(force.data) {
            if active != usize::MAX {
                f[active] += value;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::{Dof6Mask, DofMap};
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LoadCase, LocalAxis, NodalLoad, Node,
    };

    /// 節点1のUxだけが自由な零長ばね系。`support_kx`は節点1の水平支点ばね剛性。
    fn spring_model(kx: f64, support_kx: Option<f64>, restraint1: Dof6Mask) -> Model {
        Model {
            nodes: vec![
                Node {
                    id: NodeId(0),
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(1),
                    coord: [0.0, 0.0, 0.0],
                    restraint: restraint1,
                    mass: None,
                    story: None,
                    support_spring: support_kx.map(|k| [k, 0.0, 0.0, 0.0, 0.0, 0.0]),
                },
            ],
            elements: vec![ElementData {
                id: ElemId(0),
                kind: ElementKind::NodalSpring,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: None,
                local_axis: LocalAxis {
                    ref_vector: [0.0, 1.0, 0.0],
                },
                end_cond: [EndCondition::Pinned, EndCondition::Pinned],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: Some([kx, 0.0, 0.0, 0.0, 0.0, 0.0]),
            }],
            load_cases: vec![LoadCase {
                origin: Default::default(),
                id: LoadCaseId(0),
                name: "TEST".to_string(),
                nodal: vec![NodalLoad::manual(
                    NodeId(1),
                    [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                )],
                member: vec![],
                kind: Default::default(),
            }],
            ..Default::default()
        }
    }

    #[test]
    fn test_assemble_global_k_adds_support_spring_diagonal() {
        let kx = 1000.0;
        let ks = 2000.0;
        let model_baseline = spring_model(kx, None, Dof6Mask(0b111110));
        let model_spring = spring_model(kx, Some(ks), Dof6Mask(0b111110));

        let dofmap_baseline = DofMap::build(&model_baseline);
        let dofmap_spring = DofMap::build(&model_spring);
        assert_eq!(dofmap_baseline.n_active(), 1);
        assert_eq!(dofmap_spring.n_active(), 1);

        let lc = LoadCaseId(0);
        let disp_baseline = crate::statics::linear::linear_static_once(&model_baseline, lc)
            .expect("baseline linear static should solve")
            .disp[1][0];
        let disp_spring = crate::statics::linear::linear_static_once(&model_spring, lc)
            .expect("spring linear static should solve")
            .disp[1][0];

        let f = 1000.0;
        assert!(
            (disp_baseline - f / kx).abs() < 1e-6 * (f / kx),
            "baseline disp should equal F/kx: got {disp_baseline}, expected {}",
            f / kx
        );
        assert!(
            (disp_spring - f / (kx + ks)).abs() < 1e-6 * (f / (kx + ks)),
            "with support spring, disp should equal F/(kx+ks): got {disp_spring}, expected {}",
            f / (kx + ks)
        );
    }

    #[test]
    fn test_support_spring_on_fixed_dof_is_ignored() {
        let mut model = spring_model(1000.0, None, Dof6Mask(0b111110));
        model.nodes[0].support_spring = Some([1.0e9, 1.0e9, 1.0e9, 1.0e9, 1.0e9, 1.0e9]);
        let dofmap = DofMap::build(&model);
        assert_eq!(
            dofmap.n_active(),
            1,
            "全固定節点の support_spring は活性 DOF を増やさない"
        );
        let k = assemble_global_k(&model, &dofmap);
        assert_eq!(k.compute_nnz(), 1, "対角成分1つのみ（節点0 の寄与なし）");

        let mut model2 = spring_model(1000.0, None, Dof6Mask(0b111110));
        model2.nodes[1].support_spring = Some([500.0, 999.0, 999.0, 999.0, 999.0, 999.0]);
        let dofmap2 = DofMap::build(&model2);
        assert_eq!(dofmap2.n_active(), 1, "Ux 以外は restraint で固定のまま");
        let terms = support_spring_terms(&model2, &dofmap2);
        assert_eq!(
            terms.len(),
            1,
            "固定されている Uy/Uz/Rx/Ry/Rz 成分は列挙されない"
        );
        assert!((terms[0].1 - 500.0).abs() < 1e-9, "Ux 成分のみ有効");
    }

    #[test]
    fn test_isolated_node_with_support_spring_stays_inactive() {
        let mut model = spring_model(1000.0, None, Dof6Mask(0b111110));
        model.nodes.push(Node {
            id: NodeId(2),
            coord: [5000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: Some([100.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        });
        let dofmap = DofMap::build(&model);
        assert_eq!(dofmap.n_active(), 1);
        let g2 = NodeId(2).index() * DOF_PER_NODE;
        assert!(dofmap.active(g2).is_none());
    }
}
