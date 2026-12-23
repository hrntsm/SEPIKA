//! 保有水平耐力と設計用 Ds の採用に必要な確認事項。

use super::HoldingModel;
use sepika_core::model::ElementKind;
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use sepika_design_jp::secondary::steel_ds::{story_scopes, SteelDsChecks};
use sepika_design_jp::MemberKind;
use sepika_solver::nonlinear::pushover::PushoverResult;
use sepika_solver::statics::analysis::SeismicDir;

impl HoldingModel<'_> {
    /// 解析入力を照合した壁せん断破壊時の run と、初回崩壊時の Ds 採用状況に対応する保留理由。
    pub fn adoption_reasons(
        &self,
        direction: SeismicDir,
        wall_failure_run: Option<&PushoverResult>,
        first_collapse_ds: bool,
        steel_checks: Option<&SteelDsChecks>,
    ) -> Vec<String> {
        let wall_failure_run = wall_failure_run.filter(|run| run.rc_wall_shear_break().is_some());
        let mut reasons = Vec::new();
        let mut hold = |condition: &str, evidence: &str| {
            reasons.push(format!("{condition}は採用保留。{evidence}"))
        };
        hold(
            "Ai/Qun外力分布",
            "保存加力条件と層外力は照合できますが、Qun分布への変更に必要な全体崩壊形・非崩壊部分の成立証拠はありません",
        );
        hold(
            "全体・部分・局部崩壊形",
            "先行する抵抗喪失の有無を評価点や選定理由だけでは確認できません。未崩壊時は確認済耐力の採用条件を別途確認してください",
        );
        if !first_collapse_ds {
            hold(
                "非崩壊階の別途Ds応力",
                "非崩壊階の識別と別途評価応力の証拠がありません。目的ごとの単一run/stepでは階別の別途評価を保持できません",
            );
        }
        if wall_failure_run.is_none() {
            hold(
                "壁せん断破壊時のβu",
                "対象壁と破壊状態の対応が未確認です。確定点の負担力・βuやせん断降伏履歴だけでは、必要な壁破壊時の応力状態を証明できません",
            );
        }
        hold(
            "Ds/Quの脆性部材除外整合",
            "除外対象・除外後のDs/Qu双方の応力と成立条件を対応付ける証拠がありません。部材群耐力入力は除外の証拠ではありません",
        );
        hold(
            "局部崩壊時の鉛直支持",
            "局部崩壊の対象と崩壊後の鉛直荷重支持力の確認がありません。水平切断面の釣合いでは代替できません",
        );
        hold(
            "未崩壊の確認済耐力Qu",
            "未崩壊の確認済耐力として利用する適用条件と全層の成立証拠がありません。Qu≥Qunだけでは採用できません",
        );
        hold(
            "連層壁脚拘束のDs/Qu対応",
            "回転系破壊の連層壁への該当性と、Ds時の浮上り・沈み込み拘束及びQu時の拘束状態との対応が未確認です",
        );
        hold(
            "直交梁押さえ効果",
            "対象への該当性と作用軸力・負担せん断力・部材種別及びDs採用条件の証拠がありません。立体モデルであることだけでは効果の有無・適切性を確認できません",
        );
        hold(
            "ピロティ設計方針・単独柱変動軸力",
            "形式への該当性、層崩壊回避又は許容の設計方針、単独柱の変動軸力・外力分布・変形集中等の必要な検討が未確認です",
        );
        hold(
            "ピロティの性能確認",
            "対象への該当性と設計方針に対応する性能確認の証拠がありません。単独柱未崩壊の機構やDsの割増しでも性能確認を省略できません",
        );
        if let Some(reason) =
            self.ds_conditions(direction, wall_failure_run, first_collapse_ds, steel_checks)
        {
            reasons.push(reason);
        }
        reasons
    }

    fn ds_conditions(
        &self,
        direction: SeismicDir,
        wall_failure_run: Option<&PushoverResult>,
        first_collapse_ds: bool,
        steel_checks: Option<&SteelDsChecks>,
    ) -> Option<String> {
        let model = self.original;
        let members: Vec<_> = model
            .elements
            .iter()
            .filter(|e| {
                matches!(e.kind, ElementKind::Beam)
                    && e.nodes.len() == 2
                    && !sepika_design_jp::secondary::holding_members::is_rc_wall_girder(
                        self.expanded(),
                        e,
                    )
                    && matches!(
                        MemberKind::try_of_element(e, model),
                        Ok(MemberKind::Column | MemberKind::Girder)
                    )
            })
            .collect();
        let mut by_node = std::collections::BTreeMap::<_, Vec<_>>::new();
        for &member in &members {
            for &node in &member.nodes {
                by_node.entry(node).or_default().push(member);
            }
        }
        let mut reasons = Vec::new();
        let wall_failure = wall_failure_run.and_then(|run| run.rc_wall_shear_break());
        for wall in model
            .elements
            .iter()
            .filter(|e| e.kind == ElementKind::Wall)
        {
            if member_structure_kind(model, wall) == StructureKind::Rc
                && !wall_failure.is_some_and(|failure| failure.walls.contains(&wall.id))
            {
                reasons.push(format!(
                    "RC壁 ID {}: Ds算定階の崩壊時応力・破壊形式の確認情報がありません。",
                    wall.id.0
                ));
            }
        }
        for plate in model
            .wall_plates
            .iter()
            .filter(|p| model.wall_plate_becomes_element(p))
        {
            let failure_confirmed =
                wall_failure_run
                    .zip(wall_failure)
                    .is_some_and(|(run, failure)| {
                        run.wall_history.as_ref().is_some_and(|history| {
                            history.iter().any(|record| {
                                record.step == failure.step
                                    && record.plate == Some(plate.id)
                                    && failure.walls.contains(&record.elem)
                            })
                        })
                    });
            if model
                .wall_plate_material(plate)
                .is_some_and(|m| m.category == sepika_core::model::MaterialCategory::Concrete)
                && !failure_confirmed
            {
                reasons.push(format!(
                    "RC壁版 ID {}: Ds算定階の崩壊時応力・破壊形式の確認情報がありません。",
                    plate.id.0
                ));
            }
        }
        let axis = match direction {
            SeismicDir::X => 0,
            SeismicDir::Y => 1,
        };
        let steel_columns: Vec<_> = members
            .iter()
            .filter(|e| {
                MemberKind::of_element(e, model) == MemberKind::Column
                    && member_structure_kind(model, e) == StructureKind::S
            })
            .collect();
        let steel_reviewed = steel_checks.is_some_and(|checks| {
            let scopes = story_scopes(model);
            !scopes.is_empty()
                && scopes.iter().all(|(layer, scope)| {
                    checks.get(layer).is_some_and(|check| {
                        !check.pending(scope.braced)
                            && (check.mechanism_clear != Some(true)
                                || scope.members.keys().all(|id| check.hinges.contains_key(id)))
                    })
                })
        });
        if !steel_reviewed && !steel_columns.is_empty() {
            reasons.push("S造の柱梁群は崩壊形・非ヒンジ柱・接合部・横補剛と根拠が未確認です。FD柱・梁がある場合は除去時の局部崩壊も確認してください。".into());
        }
        for member in &members {
            let structure = member_structure_kind(model, member);
            let concrete = structure == StructureKind::Rc;
            let steel = structure == StructureKind::S;
            if !concrete && !steel {
                continue;
            }
            let kind = MemberKind::of_element(member, model);
            let column_checked_separately = kind == MemberKind::Column
                && model.element_section(member).is_some_and(|section| {
                    matches!(
                        section.shape,
                        Some(
                            sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                                | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
                        )
                    )
                });
            if concrete && !column_checked_separately {
                reasons.push(format!("RC部材 ID {}: Ds算定階の崩壊時応力・破壊形式の確認情報がありません。選択step・解析ヒンジ履歴だけでは確定できません。", member.id.0));
            }
            if kind == MemberKind::Column && (concrete || !steel_reviewed) {
                let beams: std::collections::BTreeSet<_> = member
                    .nodes
                    .iter()
                    .flat_map(|n| by_node.get(n).into_iter().flatten())
                    .filter(|beam| {
                        MemberKind::of_element(beam, model) == MemberKind::Girder
                            && (steel
                                || model
                                    .node(beam.nodes[0])
                                    .zip(model.node(beam.nodes[1]))
                                    .is_some_and(|(i, j)| j.coord[axis] != i.coord[axis]))
                    })
                    .map(|e| e.id.0.to_string())
                    .collect();
                reasons.push(format!("{}非ヒンジ柱種別: 柱 ID {}、計算方向 {:?} の接続梁 ID [{}]（{}）。非ヒンジ柱に該当するか、該当時の接続梁・接合部材の採用種別が未確認です。", if concrete { "RC" } else { "S" }, member.id.0, direction, beams.into_iter().collect::<Vec<_>>().join("、"), if concrete {"直交梁を除く"} else {"直交梁を含む"}));
            }
            if concrete && kind == MemberKind::Girder && !steel_columns.is_empty() {
                reasons.push(format!("S柱を含む架構のRC基礎梁候補: RC梁 ID {}（層外を含む）。基礎梁用途・塑性ヒンジ・限定換算の適用条件・RCのFD回避が未確認です。地域限定のRC→S種別換算を一般適用しません。", member.id.0));
            }
        }
        for column in steel_columns {
            reasons.push(format!("S柱 ID {}: 柱脚の有無・形式、露出柱脚アンカーボルトの伸び能力・保有耐力接合・認定条件が未確認です。伸び能力あり非保有耐力接合の1階Ds割増等、保有耐力接合の柱ヒンジ仮定と上部構造Ds、伸び能力なし非保有耐力接合の群Dを選択できません。群Dを0.05割増対象にしません。", column.id.0));
        }
        for (node, connected_members) in by_node {
            if connected_members
                .iter()
                .all(|e| member_structure_kind(model, e).is_steel_like())
            {
                if !steel_reviewed && connected_members.len() >= 2 {
                    reasons.push(format!(
                        "S接合部 節点 ID {} の異種別判定の対象が未確認です。",
                        node.0
                    ));
                }
                continue;
            }
            let connected: Vec<_> = connected_members
                .iter()
                .filter(|e| {
                    matches!(
                        member_structure_kind(model, e),
                        StructureKind::Rc | StructureKind::S
                    )
                })
                .map(|e| e.id.0.to_string())
                .collect();
            if connected.len() >= 2 {
                reasons.push(format!("接合部 節点 ID {}・部材 ID [{}]: 崩壊時に塑性ヒンジ又は脆性破壊を生じる対象部材の識別と、その対象だけの最低種別が未確認です。", node.0, connected.join("、")));
            }
        }
        (!reasons.is_empty()).then(|| {
            let status = if first_collapse_ds {
                "建物全体の合否は判定保留"
            } else {
                "Ds判定保留（必要保有水平耐力・合否は算定不能）"
            };
            format!(
                "{status}: 自動・手動ランクのいずれも次の確認不足を補えません。\n{}",
                reasons.join("\n")
            )
        })
    }
}
