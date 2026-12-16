use sepika_core::model::{ElementData, Model};
use sepika_element::behavior::{ElementBehavior, LoadedFrameResponse};

/// 同一試行状態の荷重応答を取得し、所有要素の欠落・不正応答を拒否する。
pub(crate) fn member_recording_responses(
    model: &Model,
    behaviors: &[Box<dyn ElementBehavior>],
    analysis: &str,
) -> Result<Vec<Option<LoadedFrameResponse>>, String> {
    if model.elements.len() != behaviors.len() {
        return Err(format!(
            "{analysis}の部材記録: 要素数と応答数が一致しません"
        ));
    }
    model
        .elements
        .iter()
        .zip(behaviors)
        .map(|(elem, behavior)| {
            if !behavior.owns_frame_member_loads() {
                return Ok(None);
            }
            let error = |reason| format!("要素 ID {} の{analysis}部材記録: {reason}", elem.id.0);
            let response = behavior
                .state_frame_load_response()
                .map_err(error)?
                .ok_or_else(|| error("荷重所有要素の同一試行応答がありません".into()))?;
            if elem.nodes.len() != 2 || response.nodal_residual.data.len() != behavior.n_dof() {
                return Err(error("荷重応答の自由度数が一致しません".into()));
            }
            if response
                .nodal_residual
                .data
                .iter()
                .chain(&response.physical_frame_end_force_global)
                .chain(&response.flex_face_force_local)
                .any(|v| !v.is_finite())
            {
                return Err(error("荷重応答に非有限値があります".into()));
            }
            response.section.recover(&[0.0, 0.5, 1.0]).map_err(error)?;
            Ok(Some(response))
        })
        .collect()
}

pub(crate) struct MemberAxis {
    pub ends: [[f64; 3]; 2],
    pub offsets: [[f64; 3]; 2],
    pub length_mm: f64,
}

impl MemberAxis {
    pub fn resolve(model: &Model, elem: &ElementData) -> Result<Self, String> {
        let ends = model.member_axis_coords(elem)?;
        let offsets = sepika_element::frame::eccentric::resolved_offsets(elem, model, ends);
        Ok(Self {
            ends,
            offsets,
            length_mm: sepika_core::geom::vec3::dist(ends[0], ends[1]),
        })
    }

    pub fn displacements(
        &self,
        elem: &ElementData,
        map: &sepika_core::dof::DofMap,
        disp: &[f64],
    ) -> [[f64; 6]; 2] {
        let nodes = std::array::from_fn(|side| {
            std::array::from_fn(|dof| {
                let g = elem.nodes[side].index() * 6 + dof;
                map.active(g)
                    .and_then(|a| disp.get(a as usize).copied())
                    .unwrap_or(0.0)
            })
        });
        sepika_element::frame::eccentric::end_displacements(nodes, self.offsets)
    }
}

/// 弦からの材端回転角 [rad] を (ry_i, rz_i, ry_j, rz_j) 順で返す。材長 [mm] は正。
pub(crate) fn end_rotations(
    frame: &sepika_element::transform::LocalFrame,
    length: f64,
    d_i: [f64; 6],
    d_j: [f64; 6],
) -> (f64, f64, f64, f64) {
    use sepika_core::geom::vec3::dot as dot3;
    let ey = frame.rot[1];
    let ez = frame.rot[2];
    let u_i = [d_i[0], d_i[1], d_i[2]];
    let u_j = [d_j[0], d_j[1], d_j[2]];
    let r_i = [d_i[3], d_i[4], d_i[5]];
    let r_j = [d_j[3], d_j[4], d_j[5]];
    let chord_v = (dot3(u_j, ey) - dot3(u_i, ey)) / length;
    let chord_w = (dot3(u_j, ez) - dot3(u_i, ez)) / length;
    let ry_i = dot3(r_i, ey) + chord_w;
    let rz_i = dot3(r_i, ez) - chord_v;
    let ry_j = dot3(r_j, ey) + chord_w;
    let rz_j = dot3(r_j, ez) - chord_v;
    (ry_i, rz_i, ry_j, rz_j)
}
