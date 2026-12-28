use super::{resolve_wall_concrete_hysteresis, resolve_wall_shear_hysteresis};
use crate::frame::steel_brace::SteelBrace;
use crate::wall::misc_wall::{is_rc_wall, wall_is_seismic};
use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
use sepika_core::model::{
    AnalysisKind, DamperKind, ElementData, ElementKind, HysteresisModel, Model,
};

/// 壁展開後の部材に対する解析種別ごとのモデル化上の注意。
pub fn modeling_diagnostics(elem: &ElementData, model: &Model) -> Vec<Diagnostic> {
    let mut rows = vec![];
    match elem.kind {
        ElementKind::Brace if SteelBrace::applies(elem, model, AnalysisKind::Incremental) => {
            rows.push(Diagnostic::warning("D03007","圧縮側の安定耐力で頭打ちとするため、座屈前の最大圧縮力と接合部に伝わる力を過小評価するおそれがあります。接合部・周辺部材の最大力と大変形後の劣化・破断を別途確認してください。").member(elem.id).at("増分解析"));
        }
        ElementKind::Damper
            if matches!(
                model.damper_props(elem.id).unwrap_or_default().kind,
                DamperKind::Maxwell
            ) =>
        {
            rows.push(Diagnostic::new("D03008",DiagSeverity::Info,"マクスウェル型ダンパーは正の時間刻みを与えない解析では不活性です。力・剛性はともに0です。").member(elem.id).at("静的・線形解析"));
        }
        ElementKind::Wall if wall_is_seismic(elem, model) && is_rc_wall(elem, model) => {
            for (kind, label) in [
                (AnalysisKind::Incremental, "増分解析"),
                (AnalysisKind::TimeHistory, "非線形時刻歴解析"),
            ] {
                if matches!(
                    resolve_wall_shear_hysteresis(elem, model, kind),
                    HysteresisModel::Standard
                ) {
                    rows.push(Diagnostic::warning("D03009","耐震壁の面内せん断ばねに標準型を指定しています。除荷開始剛性が初期剛性のままとなり、履歴吸収エネルギーを過大評価するおそれがあります。").member(elem.id).at(label));
                }
                if matches!(
                    resolve_wall_concrete_hysteresis(elem, model, kind),
                    HysteresisModel::Retrograde
                ) {
                    rows.push(Diagnostic::warning("D03010","耐震壁の壁柱に逆行型を指定しています。ロッキング時に圧縮側の応力が抜けず、曲げ寄与を過大評価するおそれがあります。").member(elem.id).at(label));
                }
            }
        }
        _ => {}
    }
    rows
}

pub fn beam_reference_diagnostics(
    elem: &ElementData,
    model: &Model,
) -> (Option<Diagnostic>, Vec<super::BeamReferenceRatios>) {
    let Some(reference) = model.resolved_rc_beam_reference(elem.id) else {
        return (None, Vec::new());
    };
    if crate::frame::beam::is_elastic_wall_girder(model, elem) {
        let warning = model.member_rc_beam_reference(elem.id).map(|_| {
            Diagnostic::warning(
                "D03011",
                format!(
                    "部材 ID {} は壁上下の剛梁として弾性で扱うため、材端集中ばね専用のRC梁基準を適用しません。",
                    elem.id.0
                ),
            )
            .member(elem.id)
            .at("非線形解析")
        });
        return (warning, Vec::new());
    }
    let sections = super::rc_beam_reference_ratios(elem, model);
    let directional = matches!(
        reference,
        sepika_core::model::RcBeamReference::DirectionalHalfSpan { .. }
    );
    let assumption = (!sections.is_empty() && directional).then(|| {
            Diagnostic::warning("D03006", "各端の半スパンを基準に、曲げ骨格に軸力を加算しません。反曲点位置・軸力・材途中の先行降伏により変形や局所応力を過小評価するおそれがあります。").member(elem.id)
    });
    (assumption, sections)
}
