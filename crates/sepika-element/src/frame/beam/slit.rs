use crate::wall::misc_wall::InFrameMiscWallGeometry;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::model::{ElementData, Model, SlitStiffness};

#[derive(Default, Clone, Copy)]
pub(super) struct SlitPlane {
    pub manual: bool,
    heights_mm: [f64; 2],
    opening: [Option<[f64; 2]>; 2],
}

impl SlitPlane {
    pub fn add_strip(
        &mut self,
        wall: &InFrameMiscWallGeometry,
        sign: f64,
        height_mm: f64,
        reversed: bool,
        opening_count: usize,
    ) {
        let side = usize::from(sign < 0.);
        self.manual |= self.heights_mm[side] > 0.;
        self.heights_mm[side] = height_mm;
        if let Some([x0, _, x1, _]) = wall.envelope {
            self.manual |= opening_count != 1;
            self.opening[side] = Some(if reversed {
                [wall.lw - x1, wall.lw - x0]
            } else {
                [x0, x1]
            });
        } else if opening_count != 0 || !wall.slit.beam_face[1 - side] {
            self.manual = true;
        }
    }

    pub fn factors(
        &self,
        model: &Model,
        data: &ElementData,
        plane: usize,
        depth_mm: f64,
        eligible: bool,
    ) -> Result<Option<[f64; 2]>, String> {
        if (!self.manual && self.heights_mm == [0.; 2])
            || model.stress_cfg.rc_frame_stiffness.slit == SlitStiffness::WeightOnly
        {
            return Ok(None);
        }
        let axis = ["y", "z"][plane];
        let error = |reason: &str| {
            format!("部材 ID {} 局所{axis}方向の完全スリット付き雑壁（{reason}）。部材別に面内EI・GAの正の有限な倍率を指定してください。",data.id.0)
        };
        if let Some(pair) = model.slit_factors(data.id)[plane] {
            if pair.iter().any(|x| !x.is_finite() || *x <= 0.) {
                return Err(error("倍率が不正"));
            }
            return Ok(Some(pair));
        }
        if self.manual || !eligible {
            return Err(error("袖壁・複合断面または取付形状がJSCA式の対象外"));
        }
        let adjacency = NodeAdjacency::primary_frame(model);
        // 屋上では梁芯が柱の解析上端を越えても、梁断面内の接合高さで柱面が定まる。
        let mut joint = data.clone();
        if data
            .end_offsets_mm
            .iter()
            .all(|offset| offset[2].abs() < depth_mm / 2.)
        {
            for offset in &mut joint.end_offsets_mm {
                offset[2] = 0.;
            }
        }
        let Some([Ok(i), Ok(j)]) = girder_column_faces(model, &joint, &adjacency) else {
            return Err(error("柱面間の内法が未確定"));
        };
        let [a, b] = model
            .primary_frame_axis_ends(data)?
            .ok_or_else(|| error("材軸が未確定"))?;
        let origin = model.nodes[data.nodes[0].index()].coord;
        let along = sepika_core::geom::vec3::dot(
            std::array::from_fn(|k| a[k] - origin[k]),
            std::array::from_fn(|k| (b[k] - a[k]) / i.length_mm),
        );
        if self.opening.iter().flatten().any(|[x0, x1]| {
            *x0 > along + i.position_mm + 1e-6 || *x1 < along + j.position_mm - 1e-6
        }) {
            return Err(error("開口が内法全幅に達しない"));
        }
        let factor = jsca(j.position_mm - i.position_mm, depth_mm, self.heights_mm)
            .ok_or_else(|| error("内法・せい・増大率がJSCA式の範囲外"))?;
        Ok(Some([factor; 2]))
    }
}

impl super::BeamElement {
    /// 分割壁が取り付く区間だけの局所 y・z 方向の曲げ・せん断剛性を更新する。
    /// 戻り値は今回適用した EI, GA 倍率。局所 y, z 変位順で、元材で反映済みの方向は None。
    pub fn apply_wall_strips(
        &mut self,
        model: &Model,
        data: &ElementData,
        planes: [bool; 2],
        full_mm: Option<[f64; 2]>,
    ) -> Result<[Option<[f64; 2]>; 2], String> {
        let mut applied = [None; 2];
        let sec = model
            .element_section(data)
            .ok_or("分割壁の支持断面がありません")?;
        let existing = if model.element_material(data).is_some_and(|m| m.fc.is_some()) {
            super::construct::attached_strips(model, data, [sec.depth, sec.width])?
        } else {
            Vec::new()
        };
        let factors = super::stiffness_factors::stiffness_breakdown(model, data)?;
        for (plane, (inertia, shear)) in [
            (&mut self.iz, &mut self.as_y),
            (&mut self.iy, &mut self.as_z),
        ]
        .into_iter()
        .enumerate()
        {
            if !planes[plane] {
                continue;
            }
            let mut slit = SlitPlane {
                manual: true,
                ..Default::default()
            };
            if let Some(full) = full_mm.filter(|_| plane == 0) {
                slit.manual = false;
                slit.heights_mm = full.map(|h| (h - sec.depth / 2.).max(0.));
                if slit.heights_mm == [0.; 2] {
                    return Err("分割壁の高さが梁面に達しません".into());
                }
            }
            let attached =
                |s: &super::construct::AttachedStrip| s.plane == plane && s.length_mm > 0.;
            // 元材の完全スリットで同じ部材別倍率を適用済みなら二重に掛けない。
            if existing.iter().any(|s| attached(s) && s.detached) {
                if model.slit_factors(data.id)[plane].is_some() {
                    continue;
                }
                return Err(format!(
                    "部材 #{} に完全スリットと分割壁が重なります。EI・GA倍率を指定してください",
                    data.id.0
                ));
            }
            if let Some([ei, ga]) = slit.factors(
                model,
                data,
                plane,
                sec.depth,
                !existing.iter().any(attached)
                    && factors.wall_composite.is_none()
                    && factors.wall_girder == 1.
                    && matches!(
                        sec.shape,
                        Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
                    ),
            )? {
                applied[plane] = Some([ei, ga]);
                *inertia *= ei;
                *shear *= ga;
                if !inertia.is_finite() || !shear.is_finite() {
                    return Err("分割壁の剛性が非有限です".into());
                }
            }
        }
        self.local_stiffness_cache.take();
        Ok(applied)
    }
}

fn jsca(span_mm: f64, depth_mm: f64, heights_mm: [f64; 2]) -> Option<f64> {
    let l_m = span_mm / 1000.;
    let d_m = depth_mm / 1000.;
    if !l_m.is_finite()
        || !d_m.is_finite()
        || heights_mm.iter().any(|v| !v.is_finite() || *v < 0.)
        || l_m < 2.
        || l_m < 5.88 * d_m - 3.
        || d_m <= 0.
    {
        return None;
    }
    let mut g = [0.; 2];
    for (value, mm) in g.iter_mut().zip(heights_mm) {
        if mm == 0. {
            continue;
        }
        let h_m = (mm / 1000.).min(1.);
        *value = (0.17 * l_m + 0.51) * h_m / d_m + (1. - h_m);
        if *value <= 1. || !value.is_finite() {
            return None;
        }
    }
    match g {
        [0., 0.] => None,
        [v, 0.] | [0., v] => Some(v),
        [a, b] => Some((a.powf(2.5) + b.powf(2.5)).powf(0.4)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 片側と両側で高さの上限を個別に適用する() {
        for heights in [[500., 0.], [0., 500.]] {
            assert!((jsca(4400., 1000., heights).unwrap() - 1.129).abs() < 1e-12);
        }
        assert!((jsca(4400., 1000., [1250., 0.]).unwrap() - 1.258).abs() < 1e-12);
        assert!((jsca(4400., 650., [500., 300.]).unwrap() - 1.8194910465860399).abs() < 1e-10);
    }

    #[test]
    fn 内法下限とせいによる限界と増大率を別々に検査する() {
        let ratio = |l_mm, d_mm| jsca(l_mm, d_mm, [300., 0.]);
        assert!(ratio(2000., 600.).is_some());
        assert!(ratio(1999., 600.).is_none());
        assert!(ratio(2880., 1000.).is_none());
        assert!(ratio(2883., 1000.).is_some());
        assert!(ratio(4055., 1200.).is_none());
        assert!(ratio(4056., 1200.).is_none());
        assert!(ratio(4100., 1200.).is_some());
    }
}
