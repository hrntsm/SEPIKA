//! 新規物件の初期設定と建物入力で確認する元材の計算結果。
pub mod initial;
use sepika_core::{
    ids::ElemId,
    model::{Model, RigidZone},
};
use sepika_element::frame::beam;
use sepika_element::frame::beam::TorsionReleaseSkip;

/// 一本材の軸圧縮座屈長さ \[mm\]。強軸・弱軸の順で検定時の採用値を返す。
pub fn girder_run_lengths_mm(model: &Model, id: ElemId) -> Option<(f64, f64)> {
    model.girder_run(id)?;
    Some(sepika_design_jp::steel::frame_buckling_lengths(
        model,
        model.element(id)?,
        sepika_design_jp::MemberKind::Girder,
        None,
    ))
}

pub fn slab_attachment_candidate(
    m: &Model,
    id: ElemId,
) -> Result<Option<sepika_core::model::SlabAttachment>, String> {
    beam::slab_attachment_candidate(m, id)
}

pub struct Preview {
    pub zone: RigidZone,
    pub arms_mm: [[f64; 2]; 2],
    pub flexible_mm: [f64; 2],
    pub panels: [bool; 2],
    pub torsion_note: String,
}

pub fn preview(model: &Model, id: ElemId) -> Result<Preview, String> {
    let mut m = model.clone();
    let panels = sepika_job::apply_rigid_zones_and_panels(&mut m)?;
    let e = m
        .element(id)
        .filter(|e| e.nodes.len() == 2)
        .ok_or("柱・大梁を選択してください")?;
    use sepika_element::frame::rigid_arm::{flexible_lengths_mm, resolved_arms_mm};
    let zone = m.analysis_rigid_zone(e);
    let length_mm = m.member_length(e);
    Ok(Preview {
        zone: e.rigid_zone,
        arms_mm: resolved_arms_mm(&zone, length_mm),
        flexible_mm: flexible_lengths_mm(&zone, length_mm),
        panels: [0, 1].map(|k| panels.iter().any(|p| p.node == e.nodes[k])),
        torsion_note: match beam::i_end_torsion_release_skip(e, &m) {
            None => "解放".into(),
            Some(TorsionReleaseSkip::ModeKeep) => "建物共通で保持".into(),
            Some(TorsionReleaseSkip::UnrestrainedRotation { node }) => {
                format!("節点 #{} の回転拘束が不足するため保持", node.0)
            }
            Some(_) => "判定対象外".into(),
        },
    })
}
