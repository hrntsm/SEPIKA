//! 建物入力で確認する元材の準備計算結果。
use sepika_core::{
    ids::ElemId,
    model::{Model, RigidZone},
};
use sepika_element::frame::beam;
use sepika_element::frame::beam::TorsionReleaseSkip;
pub fn slab_attachment_candidate(
    m: &Model,
    id: ElemId,
) -> Result<Option<sepika_core::model::SlabAttachment>, String> {
    beam::slab_attachment_candidate(m, id)
}

pub struct Preview {
    pub zone: RigidZone,
    pub arms_mm: [[f64; 2]; 2],
    pub length_mm: f64,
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
    Ok(Preview {
        zone: e.rigid_zone,
        arms_mm: m.analysis_rigid_zone(e).bending_arms_mm(),
        length_mm: m.member_length(e),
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
