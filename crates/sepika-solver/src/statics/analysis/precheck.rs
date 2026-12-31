//! 解析前のモデル静的検証と特異行列診断。
//!
//! よくあるモデリングミス（節点・部材・拘束の欠如、断面/材料未割当、孤立節点）を
//! 特異行列エラーの前に検出し、「何をすれば直るか」を含む日本語メッセージで返す。
//!
//! [`model_issues`] は解析を止める不備と、入力の確認を促す警告を区別する。

use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_math::solver::SolveError;

/// 不備の対象。複数の部材・節点で同じ不備があれば該当する ID を列挙する。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum IssueTargets {
    /// 対象を特定できない不備（節点・部材・拘束が 1 つもない等）。
    Model,
    Members(Vec<ElemId>),
    Nodes(Vec<NodeId>),
}

/// 不備の重大度。
///
/// 診断（[`model_issues`]）は解析を止める不備と、解析は通るが入力の意図を
/// 確かめたい事柄の両方を返す。判定を 1 か所に持ったまま、解析前チェックが
/// 止めるのは [`IssueSeverity::Error`] だけに限るために区別する。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IssueSeverity {
    /// 解析が成立しない不備。解析前チェック（`precheck_model`）はこれで止める。
    Error,
    /// 解析を止めずに入力や解析上の仮定の確認を促す。
    Warning,
}

/// モデルの不備 1 件。
pub struct ModelIssue {
    pub code: &'static str,
    /// 解析を止めるか（[`IssueSeverity`]）。
    pub severity: IssueSeverity,
    /// 対象 ID と是正方法を含む、単体で完結する説明文。
    /// 解析前チェックはこれをそのままエラーメッセージにする。
    pub message: String,
    /// 対象 1 件ごとに添える短い説明（例: 「断面が未割当です」）。
    /// 対象別の診断に使う。
    pub short: String,
    pub targets: IssueTargets,
}

impl ModelIssue {
    /// 対象を特定できない不備。
    fn model(code: &'static str, message: impl Into<String>) -> Self {
        let message = message.into();
        Self {
            code,
            severity: IssueSeverity::Error,
            short: message.clone(),
            message,
            targets: IssueTargets::Model,
        }
    }

    /// 部材を名指しする不備。`what` と `remedy` から説明文を組み立てる。
    fn members(
        code: &'static str,
        what: &str,
        label: &str,
        ids: Vec<ElemId>,
        short: &str,
        remedy: &str,
    ) -> Self {
        let raw: Vec<u32> = ids.iter().map(|id| id.0).collect();
        Self {
            code,
            severity: IssueSeverity::Error,
            message: id_list_message(what, label, &raw, remedy),
            short: short.to_string(),
            targets: IssueTargets::Members(ids),
        }
    }

    /// 節点を名指しする不備。
    fn nodes(
        code: &'static str,
        what: &str,
        label: &str,
        ids: Vec<NodeId>,
        short: &str,
        remedy: &str,
    ) -> Self {
        let raw: Vec<u32> = ids.iter().map(|id| id.0).collect();
        Self {
            code,
            severity: IssueSeverity::Error,
            message: id_list_message(what, label, &raw, remedy),
            short: short.to_string(),
            targets: IssueTargets::Nodes(ids),
        }
    }

    /// 解析は止めない警告へ落とす。
    fn warn(mut self) -> Self {
        self.severity = IssueSeverity::Warning;
        self
    }
}

/// 「{what}: {label}{id 列}。{remedy}」形式の説明文を組み立てる。
/// ID は先頭 5 件までを挙げ、残りは件数へまとめる。
fn id_list_message<T: std::fmt::Display>(
    what: &str,
    label: &str,
    ids: &[T],
    remedy: &str,
) -> String {
    const HEAD: usize = 5;
    let head: Vec<String> = ids.iter().take(HEAD).map(|id| id.to_string()).collect();
    let more = if ids.len() > HEAD {
        format!(" 他{}件", ids.len() - HEAD)
    } else {
        String::new()
    };
    format!("{what}: {label}{}{more}。{remedy}", head.join(", "))
}

/// 支持部材を利用者向けの短い識別子へ整える。主架構は要素 ID、二次部材は安定 ID。
fn support_label(support: sepika_core::model::SupportMemberId) -> String {
    match support {
        sepika_core::model::SupportMemberId::Primary(elem) => format!("主架構 部材 {}", elem.0),
        sepika_core::model::SupportMemberId::Secondary(id) => format!("二次部材 {}", id.0),
    }
}

/// モデルの不備と解析前の警告を集める。
///
/// 返す順は「モデル検証 → モデル全体の欠落 → 部材の入力不備 → 節点参照の不整合」で、
/// `precheck_model` は最初のエラーで停止する。
///
/// 先頭のモデル検証（[`Model::validate`]）が失敗したときは、その 1 件だけを返して
/// 打ち切る。
pub fn model_issues(model: &Model) -> Vec<ModelIssue> {
    assembled_issues(model, model)
}

fn assembled_issues(model: &Model, building: &Model) -> Vec<ModelIssue> {
    if let Err(error) = model.validate_frame_node_counts() {
        return vec![ModelIssue::model("D00001", error.to_string())];
    }
    let mut issues = if model.stories.is_empty() {
        Vec::new()
    } else {
        model
            .story_level_diagnostics()
            .into_iter()
            .map(|message| ModelIssue::model("D00002", message))
            .collect()
    };
    if let Err(error) = model.validate_member_load_directions() {
        issues.push(ModelIssue::model("D00003", error));
    }

    if let Err(e) = model.validate() {
        if matches!(e, sepika_core::error::CoreError::InvalidInput(_)) {
            issues.push(ModelIssue::model(
                "D00004",
                format!("モデル検証エラー: {e}。入力条件を修正してください。"),
            ));
            return issues;
        }
        issues.push(ModelIssue::model(
            "D00005",
            format!(
                "モデル検証エラー: {e}。モデルの ID 参照が壊れています。\
             直前の編集を取り消すか、保存済みのプロジェクトファイルを開き直してください。"
            ),
        ));
        return issues;
    }
    if let Err(error) = model.validate_slab_placements() {
        issues.push(ModelIssue::model("D00006", error));
    }

    if let Err(error) = model.validate_local_frames() {
        issues.push(ModelIssue::model("D00007", error));
    }

    if model.nodes.is_empty() {
        issues.push(ModelIssue::model(
            "D06000",
            "節点がありません。節点を追加してください。",
        ));
    }
    let unresolved_start = issues.len();
    member_property_issues(model, &mut issues);
    if issues.len() > unresolved_start {
        return issues;
    }
    if let Err(error) = sepika_load::floor::validate_one_way_directions(model) {
        issues.push(ModelIssue::model("D04000", error.to_string()));
        return issues;
    }
    if model.elements.is_empty() {
        issues.push(ModelIssue::model(
            "D06001",
            "部材がありません。部材を追加してください。",
        ));
    }
    use sepika_core::dof::Dof;
    if !model.nodes.iter().any(|n| {
        [Dof::Ux, Dof::Uy, Dof::Uz, Dof::Rx, Dof::Ry, Dof::Rz]
            .into_iter()
            .any(|d| n.has_support(d))
    }) {
        issues.push(ModelIssue::model(
            "D06002",
            "拘束(支点)または有効な支点ばねが 1 つもありません。境界条件に支点を設定してください\
             (拘束がないと構造全体が剛体移動し、剛性行列が特異になります)。",
        ));
    }
    member_section_issues(model, &mut issues);
    if let Err(reason) =
        sepika_element::factory::ensure_wall_side_column_analysis(model, None, "線形解析", None)
    {
        issues.push(ModelIssue::model("D03000", reason));
    }
    member_wall_issues(model, &mut issues);
    remaining_model_issues(model, building, issues)
}

/// 部材単位の弾性準備診断を公開解析と同じ順で返す。
/// 他部材の不備による早期終了やモデル全体の診断は含めない。
pub fn elastic_member_issues(model: &Model) -> Vec<ModelIssue> {
    let mut issues = Vec::new();
    member_property_issues(model, &mut issues);
    member_section_issues(model, &mut issues);
    let index = sepika_core::model::WallSideColumnIndex::build(model);
    for data in &model.elements {
        if let Some(reason) = sepika_element::factory::wall_side_column_input_issue_with_index(
            data, model, None, &index,
        ) {
            issues.push(ModelIssue {
                code: "D03002",
                severity: IssueSeverity::Error,
                message: reason.clone(),
                short: reason,
                targets: IssueTargets::Members(vec![data.id]),
            });
        }
    }
    member_wall_issues(model, &mut issues);
    issues.retain(|issue| {
        issue.severity == IssueSeverity::Error && matches!(issue.targets, IssueTargets::Members(_))
    });
    issues
}

fn member_property_issues(model: &Model, issues: &mut Vec<ModelIssue>) {
    use sepika_core::model::ElementKind;
    for elem in &model.elements {
        if elem.kind.is_primary_frame_support() || matches!(elem.kind, ElementKind::Brace) {
            if let Some(reason) =
                sepika_element::factory::elastic_stiffness_input_issue(elem, model)
            {
                issues.push(ModelIssue {
                    code: "D03003",
                    severity: IssueSeverity::Error,
                    message: reason.clone(),
                    short: reason,
                    targets: IssueTargets::Members(vec![elem.id]),
                });
                continue;
            }
        }
        if let Some(section) = model.element_section(elem) {
            if let Err(reason) = section.ensure_properties_resolved() {
                issues.push(ModelIssue::members(
                    "D06003",
                    &format!("断面性能を算定できません: {reason}"),
                    "ID ",
                    vec![elem.id],
                    &reason,
                    "断面の入力値と算定元を確認してください。",
                ));
            }
        }
    }
}

fn member_section_issues(model: &Model, issues: &mut Vec<ModelIssue>) {
    use sepika_core::model::ElementKind;
    use sepika_element::factory::MissingMemberAssignment;
    let collect_ids = |assignment: MissingMemberAssignment| {
        model
            .elements
            .iter()
            .filter(|e| assignment.applies_to(e, model))
            .map(|e| e.id)
            .collect::<Vec<_>>()
    };
    let no_section = collect_ids(MissingMemberAssignment::Section);
    if !no_section.is_empty() {
        issues.push(ModelIssue::members(
            "D06004",
            "断面が未割当の部材があります",
            "ID ",
            no_section,
            MissingMemberAssignment::Section.reason(),
            "部材に断面を割り当ててください。",
        ));
    }
    let no_material = collect_ids(MissingMemberAssignment::Material);
    if !no_material.is_empty() {
        issues.push(ModelIssue::members(
            "D06005",
            "材料が未割当の断面を使う部材があります",
            "ID ",
            no_material,
            MissingMemberAssignment::Material.reason(),
            "断面に材料を割り当ててください。",
        ));
    }

    let no_rebar = collect_ids(MissingMemberAssignment::MainRebar);
    if !no_rebar.is_empty() {
        issues.push(ModelIssue::members(
            "D06006",
            "主筋の材料が未割当の断面を使う部材があります",
            "ID ",
            no_rebar,
            MissingMemberAssignment::MainRebar.reason(),
            "断面に主筋の材料を割り当ててください。",
        ));
    }
    let no_shear_rebar = collect_ids(MissingMemberAssignment::ShearRebar);
    if !no_shear_rebar.is_empty() {
        issues.push(ModelIssue::members(
            "D06007",
            "せん断補強筋の材料が未割当の断面を使う部材があります",
            "ID ",
            no_shear_rebar,
            MissingMemberAssignment::ShearRebar.reason(),
            "断面にせん断補強筋の材料を割り当ててください。",
        ));
    }
    use sepika_core::model::MemberPosition;
    for elem in model
        .elements
        .iter()
        .filter(|e| e.kind.requires_section_and_material())
    {
        for (position, label) in [
            (MemberPosition::Center, ""),
            (MemberPosition::I, " i端"),
            (MemberPosition::J, " j端"),
        ] {
            let member = model.member_at_position(elem, position);
            if position != MemberPosition::Center {
                if member.section == elem.section {
                    continue;
                }
                for assignment in [
                    MissingMemberAssignment::Material,
                    MissingMemberAssignment::MainRebar,
                    MissingMemberAssignment::ShearRebar,
                ] {
                    if assignment.applies_to(&member, model) {
                        issues.push(ModelIssue::members(
                            "D06008",
                            &format!("{label}の{}", assignment.reason()),
                            "ID ",
                            vec![elem.id],
                            &format!("{label}の{}", assignment.reason()),
                            "端部断面の材料を確認してください。",
                        ));
                    }
                }
            }
            let Some(sec) = model.element_section(&member) else {
                continue;
            };
            let Some(shape) = sec.shape.as_ref() else {
                continue;
            };
            if let Err(reason) = shape.validate_rebar() {
                let section_id = sec.id.0;
                let section_name = &sec.name;
                issues.push(ModelIssue {
                    code:"D00013",
            severity: IssueSeverity::Error,
                    message: format!(
                        "実配筋の幾何が不整合な断面を使う部材 ID {}{label} があります（断面 ID {section_id}({section_name}) の配筋: {reason}）。段別本数・かぶり・断面寸法を見直してください。",
                        elem.id.0
                    ),
                    short: format!(
                        "{label}断面の実配筋の幾何が不整合です（断面 ID {section_id}({section_name}) の配筋: {reason}）"
                    ),
                    targets: IssueTargets::Members(vec![elem.id]),
                });
            }
        }
    }

    beam_shear_area_issues(model, issues);

    let invalid_concrete_fc: Vec<ElemId> = model
        .elements
        .iter()
        .filter(|e| matches!(e.kind, ElementKind::Beam))
        .filter_map(|e| {
            let shape = model.element_section(e)?.shape.as_ref()?;
            if !matches!(
                shape,
                SectionShape::RcBeamRect { .. }
                    | SectionShape::RcColumnRect { .. }
                    | SectionShape::RcColumnCircle { .. }
            ) {
                return None;
            }
            (!model
                .element_material(e)?
                .fc
                .is_some_and(|fc| fc.is_finite() && fc > 0.0))
            .then_some(e.id)
        })
        .collect();
    if !invalid_concrete_fc.is_empty() {
        issues.push(ModelIssue::members(
            "D06010",
            "RC 断面のコンクリート Fc が不正です",
            "ID ",
            invalid_concrete_fc,
            "コンクリート Fc が未設定、0 以下、または非有限値です",
            "RC のコンクリート Fc に正の有限値を設定してください。",
        ));
    }
}

fn beam_shear_area_issues(model: &Model, issues: &mut Vec<ModelIssue>) {
    use sepika_core::model::{ElementKind, PropertyBasis::Shape};

    let mut zero_shear = Vec::new();
    let mut automatic = std::collections::BTreeMap::<_, Vec<ElemId>>::new();
    for elem in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Beam)
    {
        // 初期弾性剛性は端部断面を別指定しても中央断面を使う。
        let Some(section) = model.element_section(elem) else {
            continue;
        };
        if section.as_y <= 0.0 || section.as_z <= 0.0 {
            zero_shear.push(elem.id);
            continue;
        }
        if !section
            .shape
            .as_ref()
            .is_some_and(SectionShape::supports_steel_shear_area_input)
        {
            continue;
        }
        let basis = section.property_basis;
        if basis.as_z != Shape && basis.as_y != Shape {
            continue;
        }
        let verified = model
            .element_material(elem)
            .filter(|m| m.poisson == sepika_core::section_shape::STEEL_SHEAR_POISSON)
            .and_then(|_| section.shape.as_ref()?.elastic_shear_areas_mm2());
        let warn = |source, axis: usize, area_mm2: f64| {
            source == Shape && !verified.is_some_and(|a| (area_mm2 / a[axis] - 1.).abs() < 1e-9)
        };
        let directions = match (
            warn(basis.as_z, 1, section.as_z),
            warn(basis.as_y, 0, section.as_y),
        ) {
            (true, true) => "Asz（Qy）・Asy（Qz）",
            (true, false) => "Asz（Qy）",
            (false, true) => "Asy（Qz）",
            _ => continue,
        };
        automatic.entry(directions).or_default().push(elem.id);
    }
    if !zero_shear.is_empty() {
        issues.push(ModelIssue::members(
            "D06009",
            "有効せん断断面積 As が 0 の断面を使う部材があります",
            "ID ",
            zero_shear,
            "断面の有効せん断断面積 As が 0 です",
            "断面に As（Asy・Asz）を設定してください。\
             As は正の値が必要です。As=0 はせん断剛直の指定値には使えません。",
        ));
    }
    for (directions, ids) in automatic {
        let risk = format!(
            "自動算定の {directions} は弾性解との対応を確認できず、せん断変形を過小評価するおそれがあります"
        );
        let remedy =
            "半径・ポアソン比・保存値を確認し、せん断有効断面積を再算定するか方向別に指定してください。";
        issues.push(
            ModelIssue::members(
                "D06067",
                &risk,
                "部材 ID ",
                ids,
                &format!("{risk}。{remedy}"),
                remedy,
            )
            .warn(),
        );
    }
}

fn member_wall_issues(model: &Model, issues: &mut Vec<ModelIssue>) {
    let side_edges = sepika_element::wall::side_column::SideColumnEdges::build(model);
    let undefined_side_shapes = model
        .elements
        .iter()
        .filter(|e| {
            side_edges.release_axis(e, model).is_some()
                && model.element_section(e).is_some_and(|s| s.shape.is_none())
        })
        .map(|e| e.id)
        .collect::<Vec<_>>();
    if !undefined_side_shapes.is_empty() {
        issues.push(ModelIssue::members("D06011",
            "耐震壁の側柱に断面形状が未定義の部材があります",
            "ID ", undefined_side_shapes,
            "側柱の断面形状が未定義です",
            "側柱の断面形状を指定してください。断面積・幅・せいだけでは壁との重複領域を確定できません。",
        ));
    }
}

fn remaining_model_issues(
    model: &Model,
    building: &Model,
    mut issues: Vec<ModelIssue>,
) -> Vec<ModelIssue> {
    for e in &model.elements {
        if e.kind == sepika_core::model::ElementKind::Wall {
            if let Err(message) = sepika_element::wall::shear_section::wall_shear_rigidity(e, model)
            {
                issues.push(ModelIssue {
                    code: "D03004",
                    severity: IssueSeverity::Error,
                    message,
                    short: "壁のせん断断面を算定できません".into(),
                    targets: IssueTargets::Members(vec![e.id]),
                });
            }
        }
        if let Some(msg) = sepika_element::wall::misc_wall::wall_frame_category_issue(e, model) {
            issues.push(ModelIssue {
                code: "D03005",
                severity: IssueSeverity::Error,
                message: msg,
                short: "耐震壁と周辺架構の構造種別が食い違っています".to_string(),
                targets: IssueTargets::Members(vec![e.id]),
            });
        }
    }
    {
        let crossings = sepika_core::region_gen::crossing_beams(model);
        if !crossings.is_empty() {
            let mut ids: Vec<sepika_core::ids::ElemId> = crossings
                .iter()
                .flat_map(|(a, b)| [*a, *b])
                .collect::<std::collections::BTreeSet<_>>()
                .into_iter()
                .collect();
            ids.sort_unstable_by_key(|e| e.0);
            issues.push(
                ModelIssue::members(
                    "D06012",
                    "節点を共有せずに交差する大梁があります",
                    "部材 ",
                    ids,
                    "交差する大梁（節点を共有していません）",
                    "交点に節点を作って梁を分割してください。\
                     このままでは床領域の検出が実際の区画とずれます。",
                )
                .warn(),
            );
        }
    }

    {
        let overlaps = model.same_kind_support_overlaps();
        if !overlaps.is_empty() {
            const HEAD: usize = 5;
            let listed = overlaps
                .iter()
                .take(HEAD)
                .map(|overlap| {
                    format!(
                        "{} と {}（位置 [{:.0}, {:.0}, {:.0}] mm）",
                        support_label(overlap.first),
                        support_label(overlap.second),
                        overlap.midpoint[0],
                        overlap.midpoint[1],
                        overlap.midpoint[2]
                    )
                })
                .collect::<Vec<_>>()
                .join("、");
            let more = if overlaps.len() > HEAD {
                format!(" 他{}件", overlaps.len() - HEAD)
            } else {
                String::new()
            };
            issues.push(ModelIssue::model(
                "D06013",
                format!(
                    "同じ位置に重なった同種の支持部材があります（{listed}{more}）。\
                 同じ材軸上で大梁・柱どうし、または小梁・間柱どうしを重ねて配置すると、\
                 どちらが荷重を受けるか一意に決まりません。重複した部材を削除するか、\
                 材軸を分けて配置してください。"
                ),
            ));
        }
    }

    {
        for sm in model.beams().chain(model.posts()) {
            if let Some(section) = sm.section.and_then(|sid| model.sections.get(sid.index())) {
                if let Err(error) = Model::validate_secondary_section_use(sm, section) {
                    issues.push(ModelIssue::model("D00008", error.to_string()));
                }
            }
        }
        let n = sepika_core::region_rebuild::unassigned_beam_count(model);
        if n != 0 {
            issues.push(ModelIssue::model(
                "D06014",
                format!(
                    "どの床領域にも所属しない小梁が {n} 本あります。\
                 小梁の配置または床領域の境界を確認してください。"
                ),
            ));
        }
        let n = sepika_core::wall_region_rebuild::unassigned_post_count(model);
        if n != 0 {
            issues.push(ModelIssue::model(
                "D06015",
                format!(
                    "どの壁領域にも所属しない間柱が {n} 本あります。\
                 間柱の配置または壁領域の境界を確認してください。"
                ),
            ));
        }
        let gaps = match sepika_load::floor::secondary_beam_distribution_gaps(model) {
            Ok(gaps) => gaps,
            Err(error) => {
                issues.push(ModelIssue::model("D04001", error.to_string()));
                Default::default()
            }
        };
        if gaps.no_distribution != 0 {
            let n = gaps.no_distribution;
            issues.push(
                ModelIssue::model(
                    "D06016",
                    format!(
                    "床の支持境界または割当が未確定のため、二次部材小梁 {n} 本は断面検定しません。"
                ),
                )
                .warn(),
            );
        }
        {
            use sepika_core::model::LoadPurpose;
            let w_of = |sl: &sepika_core::model::Slab| model.slab_intensity(sl, LoadPurpose::Beam);
            let transfer = match sepika_load::cascade::solve(model, w_of, true) {
                Ok(transfer) => transfer,
                Err(error) => {
                    issues.push(ModelIssue::model("D04002", error.to_string()));
                    Default::default()
                }
            };
            if !transfer.invalid_end_shares.is_empty() {
                issues.push(ModelIssue::model("D06017", format!(
                    "鉛直な二次部材の端部負担率が未指定または不正です（{} 本）。間柱の両端への負担率を非負・合計100%で指定し、自由端の負担率は0%にしてください。",
                    transfer.invalid_end_shares.len()
                )));
            }
            if !transfer.unresolved.is_empty() {
                issues.push(ModelIssue::model(
                    "D06018",
                    format!(
                        "端部がどの主架構にも二次部材にも載っていない二次部材が {} 本あります。\
                         受け持った荷重の行き先がなく、解析へ渡りません。端部を大梁の材軸上、\
                         または受け側となる二次部材の内法・自由端へ載せてください\
                         （自由端に載せる場合は端部の節点を共有してください）。",
                        transfer.unresolved.len()
                    ),
                ));
            }
            fn same_secondary(
                a: &sepika_core::model::SecondaryMember,
                b: &sepika_core::model::SecondaryMember,
            ) -> bool {
                a.id == b.id
            }
            let points_equal = |a: [f64; 3], b: [f64; 3]| {
                let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
                d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
                    <= sepika_core::geom::MEMBER_AXIS_TOL_MM * sepika_core::geom::MEMBER_AXIS_TOL_MM
            };
            let node_at = |p: [f64; 3]| {
                model
                    .nodes
                    .iter()
                    .find(|n| points_equal(n.coord, p))
                    .map(|n| n.id)
            };

            let detached = model
                .beams()
                .chain(model.posts())
                .filter(|sm| sm.is_detached())
                .count();
            if detached != 0 {
                issues.push(ModelIssue::model("D06019", format!(
                    "支持部材アンカーへ解決できない二次部材が {detached} 本あります。\
                     端点座標で重量・材軸長は保持していますが、受け持った荷重の行き先が決まりません。\
                     端部を大梁の材軸上、または受け側となる二次部材の内法・自由端へ載せてください。"
                )));
            }
            let free_on_support = model
                .beams()
                .chain(model.posts())
                .filter(|sm| {
                    sm.is_cantilever()
                        && model
                            .secondary_member_end_points(sm)
                            .is_some_and(|(_, free)| {
                                node_at(free)
                                    .is_some_and(|n| model.node_has_geometric_support(n, sm))
                            })
                })
                .count();
            if free_on_support != 0 {
                issues.push(
                    ModelIssue::model("D06020", format!(
                        "幾何的には支持がある端を自由端として扱う二次部材が {free_on_support} 本あります。\
                         支持として扱う場合は端部支持条件を確認してください。"
                    ))
                    .warn(),
                );
            }
            let free_end_tie = model
                .beams()
                .chain(model.posts())
                .filter(|sm| {
                    sm.is_cantilever()
                        && model
                            .secondary_member_end_points(sm)
                            .is_some_and(|(_, free)| {
                                model.beams().chain(model.posts()).any(|other| {
                                    !same_secondary(other, sm)
                                        && other.is_cantilever()
                                        && model.secondary_member_end_points(other).is_some_and(
                                            |(_, other_free)| points_equal(other_free, free),
                                        )
                                })
                            })
                })
                .count();
            if free_end_tie != 0 {
                issues.push(
                    ModelIssue::model(
                        "D06021",
                        format!(
                            "自由端どうしが同じ節点に接する二次部材が {free_end_tie} 本あります。\
                         どちらかを受け側（支持）として扱ってください。"
                        ),
                    )
                    .warn(),
                );
            }
            if !transfer.cyclic.is_empty() {
                issues.push(ModelIssue::model(
                    "D06022",
                    format!(
                        "二次部材どうしの支持関係が一巡しています（{} 本）。互いに載せ合う形は\
                         荷重を流せません。受け側を 1 本の通し部材としてモデル化してください。",
                        transfer.cyclic.len()
                    ),
                ));
            }
            let crossings = sepika_load::cascade::secondary_crossings(model);
            if !crossings.is_empty() {
                issues.push(ModelIssue::model(
                    "D06023",
                    format!(
                        "節点を共有せずに交差している二次部材が {} 組あります。交点に接合がなく、\
                         受け側と架け側を決められません。受け側を通し、架け側を交点で分けて\
                         モデル化してください。",
                        crossings.len()
                    ),
                ));
            }
        }
        let n = sepika_core::region_rebuild::floating_slab_count(model);
        if n != 0 {
            issues.push(
                ModelIssue::model(
                    "D06024",
                    format!(
                        "大梁の区画に載らず割り当てられない床板が {n} 枚あります。\
                     浮き床板になっていないか、境界と大梁を確認してください。"
                    ),
                )
                .warn(),
            );
        }
    }

    {
        // 支持辺は分割前の材軸全長を参照するため、解析区間の先頭要素では壁外形を復元できない。
        let model = building;
        let skipped_no_section = model
            .wall_plates
            .iter()
            .filter(|p| p.section.is_none())
            .count();
        if skipped_no_section != 0 {
            issues.push(
                ModelIssue::model(
                    "D06025",
                    format!(
                        "断面未割当の壁版が {skipped_no_section} 枚あります。\
                     板厚と材料が決まらないため自重を算定できず、解析要素にも\
                     しません。"
                    ),
                )
                .warn(),
            );
        }
        let ignored_slit = model
            .wall_plates
            .iter()
            .filter(|p| {
                p.slit.any()
                    && !sepika_load::wall_plate_load::slit_specification_is_reflected(model, p)
            })
            .count();
        if ignored_slit != 0 {
            issues.push(
                ModelIssue::model(
                    "D06026",
                    format!(
                        "耐震スリットの指定が効かない壁版が {ignored_slit} 枚あります。\
                     スリットは境界が 4 節点の囲まれた壁版でのみ扱えます\
                     （境界が 4 節点でない、または境界頂点のモデル節点を引けない等で\
                     辺が柱際か梁際かを決められないため）。"
                    ),
                )
                .warn(),
            );
        }

        let both_beam_slit: Vec<_> = model
            .wall_plates
            .iter()
            .filter(|p| {
                !model.wall_divided(p.id)
                    && p.has_quad_boundary(model)
                    && p.slit.both_beam_faces()
                    && !(p.slit.column_face[0] != p.slit.column_face[1]
                        && p.has_valid_self_weight_shares(model)
                        && sepika_load::wall_plate_load::dl_ratios(model, p).is_ok())
            })
            .map(|p| p.id.0)
            .collect();
        if !both_beam_slit.is_empty() {
            let ids = both_beam_slit
                .iter()
                .map(|id| id.to_string())
                .collect::<Vec<_>>()
                .join(", ");
            issues.push(ModelIssue::model(
                "D06027",
                format!(
                    "上下の梁際がともに切れた壁版があります（壁版 {ids}）。\
                 対象は境界が 4 節点の囲まれた壁版です。\
                 柱際の一辺だけに接続した袖壁に限り、\
                 接続柱側の任意辺負担率を100%に指定してください。"
                ),
            ));
        }

        for plate in &model.wall_plates {
            if let Err(reason) = model.wall_weight(plate) {
                issues.push(ModelIssue::model("D04003", format!("壁自重: {reason}")));
            }
        }
        let stranded = sepika_load::wall_plate_load::wall_plates_without_load_path(model);
        if !stranded.is_empty() {
            let ids = stranded
                .iter()
                .map(|id| id.0.to_string())
                .collect::<Vec<_>>()
                .join(", ");
            issues.push(ModelIssue::model("D06028", format!(
                "自重の行き先が決まらない壁版があります（壁版 {ids}）。\
                 境界辺への自重負担率が未指定・不正、正の負担率の辺がスリットで縁切り、または壁版割当領域の境界が無く支持部材を解決できないためです。\
                 壁版の自重負担率（合計100%）、境界、支持部材を確認してください。"
            )));
        }
    }

    let slab_ids = |f: fn(&Model, &sepika_core::model::Slab) -> bool| -> Vec<u32> {
        model
            .slabs
            .iter()
            .filter(|s| f(model, s))
            .map(|s| s.id.0)
            .collect()
    };
    let no_slab_section = slab_ids(|m, s| m.slab_section(s).is_none());
    if !no_slab_section.is_empty() {
        issues.push(ModelIssue::model(
            "D06029",
            id_list_message(
                "断面が未割当の床があります",
                "ID ",
                &no_slab_section,
                "床に断面を割り当ててください。板厚が定まらないと自重が算定できません。",
            ),
        ));
    }
    let no_slab_material = slab_ids(|m, s| {
        m.slab_section(s).is_some_and(|_sec| {
            m.slab_plate_material(s).is_none() || m.slab_plate_thickness(s).is_none()
        })
    });
    if !no_slab_material.is_empty() {
        issues.push(ModelIssue::model(
            "D06030",
            id_list_message(
                "断面の材料または板厚が定まらない床があります",
                "ID ",
                &no_slab_material,
                "床の断面へ材料を割り当て、板厚を持つ形状にしてください。",
            ),
        ));
    }

    {
        let mut seen: std::collections::HashMap<&str, usize> = std::collections::HashMap::new();
        for s in &model.stories {
            *seen.entry(s.name.trim()).or_insert(0) += 1;
        }
        let mut dup: Vec<String> = seen
            .into_iter()
            .filter(|(_, n)| *n > 1)
            .map(|(name, _)| name.to_string())
            .collect();
        dup.sort();
        if !dup.is_empty() {
            issues.push(ModelIssue::model(
                "D06031",
                id_list_message(
                    "階名が重複しています",
                    "",
                    &dup,
                    "階名は結果の一覧・CSV の列見出しと、断面の符号＋階に使われます。\
                 どの階の値なのかを判別できないため、階の定義で名前を分けてください。",
                ),
            ));
        }
    }

    let no_diaphragm: Vec<String> = model
        .stories
        .iter()
        .filter(|s| model.diaphragms_of(s.id).next().is_none())
        .map(|s| s.name.clone())
        .collect();
    if !no_diaphragm.is_empty() {
        issues.push(
            ModelIssue::model(
                "D06032",
                id_list_message(
                    "剛床のない階があります",
                    "",
                    &no_diaphragm,
                    "水平力はその階の節点へ質量比で直接分配されます。\
                 剛床として扱う階なら、床を張って準備計算を実行し直してください。",
                ),
            )
            .warn(),
        );
    }

    {
        use sepika_core::dof::Dof;

        for story in model.stories.iter().skip(1) {
            let diaphragms: Vec<_> = model.diaphragms_of(story.id).collect();
            let single = diaphragms.len() == 1;
            for dia in diaphragms {
                let Some(master) = model.nodes.get(dia.master.index()) else {
                    continue;
                };
                let horiz_restrained =
                    master.restraint.is_fixed(Dof::Ux) || master.restraint.is_fixed(Dof::Uy);
                if !horiz_restrained {
                    continue;
                }
                let weight = diaphragm_seismic_weight(story, &dia, single);
                if weight <= 0.0 {
                    continue;
                }
                issues.push(ModelIssue::nodes("D06033",
                    &format!(
                        "{}の剛床マスターが水平拘束されているため、その階の地震力が解析に載りません",
                        story.name
                    ),
                    "節点 ID ",
                    vec![dia.master],
                    "剛床マスターが水平拘束されています",
                    "床面に構造部材（柱・大梁）が取り付くか、剛床の設定を見直してください。",
                ));
            }
        }
    }

    issues.extend(node_reference_issues(model));
    issues
}

/// 剛床が負担する地震用重量 [N]。
///
/// `RigidDiaphragm::weight` が `Some` ならその値。`None` で階に単一剛床なら
/// 層重量（[`sepika_core::model::Story::seismic_weight`]）全量。多剛床で未算定は 0。
fn diaphragm_seismic_weight(
    story: &sepika_core::model::Story,
    dia: &sepika_core::model::DiaphragmRef<'_>,
    single_on_story: bool,
) -> f64 {
    if let Some(w) = dia.weight {
        return w;
    }
    if single_on_story {
        story.seismic_weight.unwrap_or(0.0)
    } else {
        0.0
    }
}

/// 節点参照の不整合（ダングリング参照・孤立節点）を集める。
fn node_reference_issues(model: &Model) -> Vec<ModelIssue> {
    let mut issues = Vec::new();
    let mut referenced = vec![false; model.nodes.len()];
    let mut dangling: Vec<NodeId> = Vec::new();
    {
        let mut mark = |n: NodeId| match referenced.get_mut(n.index()) {
            Some(slot) => *slot = true,
            None => dangling.push(n),
        };
        for e in &model.elements {
            for n in &e.nodes {
                mark(*n);
            }
        }
        for link in &model.frame_connections {
            if let sepika_core::model::FrameConnection::Attachment { node, .. } = link {
                mark(*node);
            }
        }
        for c in &model.constraints {
            use sepika_core::model::Constraint;
            match c {
                Constraint::RigidDiaphragm { master, slaves, .. }
                | Constraint::RigidLink { master, slaves, .. } => {
                    mark(*master);
                    for s in slaves {
                        mark(*s);
                    }
                }
                Constraint::Mpc { master, terms } => {
                    mark(*master);
                    for (n, _, _) in terms {
                        mark(*n);
                    }
                }
            }
        }
        for region in &model.floor_regions {
            for n in &region.boundary {
                mark(*n);
            }
        }
        for slab in &model.slabs {
            if let Some(nodes) = slab.boundary_nodes(model) {
                nodes.into_iter().for_each(&mut mark);
            }
        }
        for plate in &model.wall_plates {
            if let Some(nodes) = plate.boundary_nodes(model) {
                nodes.into_iter().for_each(&mut mark);
            }
        }
    }
    if !dangling.is_empty() {
        dangling.sort_unstable_by_key(|n| n.0);
        dangling.dedup();
        issues.push(ModelIssue::nodes(
            "D06034",
            "存在しない節点への参照があります",
            "節点 ID ",
            dangling,
            "存在しない節点を参照しています",
            "部材・拘束・剛床・床の節点参照を確認してください\
             (節点削除後の不整合の可能性があります)。",
        ));
    }
    if model.elements.is_empty() {
        return issues;
    }
    let isolated: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| {
            !referenced.get(n.id.index()).copied().unwrap_or(true)
                && n.restraint != sepika_core::dof::Dof6Mask::FIXED
        })
        .map(|n| n.id)
        .collect();
    if !isolated.is_empty() {
        issues.push(ModelIssue::nodes(
            "D06035",
            "どの部材にも接続されていない節点があります",
            "ID ",
            isolated,
            "どの部材にも接続されていません",
            "削除するか完全固定にしてください(剛性ゼロの自由度は解析できません)。",
        ));
    }
    issues
}

/// 解析前のモデル静的検証。よくあるモデリングミスを特異行列エラーの前に検出し、
/// 「何をすれば直るか」を含むメッセージで返す。
pub(in crate::statics) fn precheck_model(model: &Model) -> Result<(), SolveError> {
    model
        .check_frame_analysis()
        .map_err(SolveError::InvalidInput)?;
    precheck_assembled(model, model)
}

pub(in crate::statics) fn precheck_assembled(
    model: &Model,
    building: &Model,
) -> Result<(), SolveError> {
    match assembled_issues(model, building)
        .into_iter()
        .find(|i| i.severity == IssueSeverity::Error)
    {
        Some(issue) => Err(SolveError::InvalidInput(issue.message)),
        None => Ok(()),
    }
}

/// 特異・非正定値または数値精度不足により正定値求解を確認できない場合の診断文。
pub(crate) fn singular_diagnosis(model: &Model) -> String {
    let n_restrained = model.nodes.iter().filter(|n| n.restraint.0 != 0).count();
    format!(
        "剛性行列が特異(非正定値)か、数値精度上信頼できる正定値求解を確認できません。架構が不安定になっている可能性があります。\
         考えられる原因: (1) 拘束が不足している(現在 {} 節点に拘束あり)、\
         (2) ピン接合が連続し回転が拘束されない部材がある、\
         (3) 断面性能(A・I)が 0 の断面がある、(4) 剛性比が大きく数値精度が不足している。",
        n_restrained
    )
}
