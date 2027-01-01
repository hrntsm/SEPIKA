//! 弾性剛性行列 12×12 の構築。

use super::element::BeamElement;
use crate::behavior::LocalMat;
use crate::frame::prismatic::bending_shear_factor;
use crate::frame::STIFFNESS_LENGTH_LIMIT_MM;

use smallvec::SmallVec;

impl BeamElement {
    /// 局所 Iz, Iy \[mm⁴\]、Asy, Asz, A \[mm²\]、J \[mm⁴\] の順。
    pub fn section_properties(&self) -> [f64; 6] {
        [self.iz, self.iy, self.as_y, self.as_z, self.a, self.j]
    }

    /// 可撓部に用いる EIz, EIy [N·mm²]、GAy, GAz, EA \[N\]、GJ [N·mm²] の順。
    pub fn rigidities(&self) -> [f64; 6] {
        [
            self.e * self.iz,
            self.e * self.iy,
            self.g * self.as_y,
            self.g * self.as_z,
            self.e * self.a,
            if self.j == 0. { 0. } else { self.g * self.j },
        ]
    }

    pub fn local_stiffness_raw(&self) -> LocalMat {
        let l = self.length;
        if l < STIFFNESS_LENGTH_LIMIT_MM {
            return LocalMat::zeros(12);
        }
        let [phiz, phiy] = self.bending_shear_factors(l);
        self.local_stiffness_with_shear_factors(phiz, phiy, [l, l])
    }

    pub(super) fn bending_shear_factors(&self, l: f64) -> [f64; 2] {
        let [eiz, eiy, gay, gaz, ..] = self.rigidities();
        [
            bending_shear_factor(eiz, gay, l),
            bending_shear_factor(eiy, gaz, l),
        ]
    }

    pub(crate) fn flexible_mass(&self) -> LocalMat {
        let [ly, lz] = self.flex_lengths_mm();
        crate::frame::prismatic::flexible_mass(
            self.mass_properties,
            self.length,
            self.bending_arms_mm(),
            [
                self.mass_shear_factors(ly)[0],
                self.mass_shear_factors(lz)[1],
            ],
        )
    }
    pub(crate) fn mass_shear_factors(&self, length_mm: f64) -> [f64; 2] {
        if !(length_mm > 0.0 && self.g > 0.0) {
            return [0.0; 2];
        }
        let [phi_z, phi_y] = self.bending_shear_factors(length_mm);
        [
            if self.as_y > 0.0 { phi_z } else { 0.0 },
            if self.as_z > 0.0 { phi_y } else { 0.0 },
        ]
    }

    fn local_stiffness_with_shear_factors(
        &self,
        phiz: f64,
        phiy: f64,
        [ly, lz]: [f64; 2],
    ) -> LocalMat {
        let [eiz, eiy, _, _, ea, gj] = self.rigidities();
        crate::frame::prismatic::elastic_stiffness(
            self.length,
            [ly, lz],
            [phiz, phiy],
            ea,
            [eiz, eiy],
            gj,
        )
    }

    /// 端部条件を要素剛性へ反映し、12×12（節点自由度のみ）を返す。
    ///
    /// ピン・半剛の端のみ、要素端回転を内部自由度へ分離し、節点回転との間に
    /// 回転ばね k_s を挟んで静縮約する。
    ///   - ピン    (k_s = 0)
    ///   - 半剛    (k_s = k_theta [N·mm/rad])
    ///
    /// 内部並びは [外部 0..11（節点 ux,uy,uz,rx,ry,rz ×2）, 内部 12..（解放した
    /// 要素端回転を出現順に並べる）]。
    fn condense_end_springs(&self, k_elem: &LocalMat) -> LocalMat {
        let released = self.end_releases();
        crate::frame::prismatic::condense_end_releases(k_elem, &released).unwrap_or_else(|| {
            panic!(
                "BeamElement の端部解放剛性を縮約できません: Kbb が特異です（解放条件を確認してください）"
            )
        })
    }

    fn stiffness_input_context(&self) -> String {
        format!(
            "部材 ID {} の弾性梁 (E={}, G={}, A={}, Iy={}, Iz={}, J={}, Asy={}, Asz={}, L={})",
            self.id.0,
            self.e,
            self.g,
            self.a,
            self.iy,
            self.iz,
            self.j,
            self.as_y,
            self.as_z,
            self.length
        )
    }

    pub(crate) fn checked_stiffness_flex_raw(&self) -> Result<LocalMat, String> {
        if !self.length.is_finite() || self.length <= STIFFNESS_LENGTH_LIMIT_MM {
            return Err(format!(
                "部材 ID {} の弾性梁の実材軸長は {STIFFNESS_LENGTH_LIMIT_MM:e} mm を超える有限値が必要です",
                self.id.0
            ));
        }
        if self
            .rigid
            .sources()
            .iter()
            .any(|pair| pair.contains(&sepika_core::model::ZoneSource::RequiresManual))
        {
            return Err(format!(
                "部材 ID {} は直交材の局所 y・z 方向への投影が等しいため剛域長の手動指定が必要です",
                self.id.0
            ));
        }
        self.rigid.validate_bending_arms(self.length, self.id)?;
        let raw = self.local_stiffness_flex_raw();
        if let Some((index, value)) = raw.data.iter().enumerate().find(|(_, v)| !v.is_finite()) {
            let operation = match (index / 12, index % 12) {
                (3 | 9, 3 | 9) => "ねじり剛性 GJ/L",
                (0 | 6, 0 | 6) => "軸剛性 EA/L",
                _ => "曲げ・せん断剛性 EI・せん断変形",
            };
            return Err(format!(
                "{} の可撓部{operation}の演算結果 K[{}, {}]={value} が非有限です",
                self.stiffness_input_context(),
                index / 12,
                index % 12
            ));
        }
        for (dof, inertia_mm4) in [(1, self.iz), (2, self.iy)] {
            if self.e * inertia_mm4 > 0.0 && raw.get(dof, dof) == 0.0 {
                return Err(format!(
                    "{} の曲げ剛性 EI が正でも可撓部の曲げ・せん断剛性 K[{dof}, {dof}] が演算で0になりました",
                    self.stiffness_input_context()
                ));
            }
        }
        Ok(raw)
    }

    pub(crate) fn validate_stiffness(&self) -> Result<(), String> {
        let raw = self.checked_stiffness_flex_raw()?;
        let condensed = crate::frame::prismatic::condense_end_releases(&raw, &self.end_releases())
            .ok_or_else(|| format!("{} の端部解放剛性を縮約できません: Kbb が特異または縮約演算が非有限です（解放条件を確認してください）", self.stiffness_input_context()))?;
        let (li, lj) = self.rigid_lengths();
        let stiffness = self.transform_flex_stiffness(&condensed);
        if stiffness.data.iter().any(|v| !v.is_finite()) {
            return Err(format!(
                "{} の剛域変換 (li={li}, lj={lj}) の演算結果が非有限です",
                self.stiffness_input_context()
            ));
        }
        Ok(())
    }

    /// 両端の局所 x, y, z 軸回りの接続。ねじり剛性がない軸は None。壁側柱の面内解放は別途適用。
    pub fn effective_rotations(&self) -> [[Option<sepika_core::model::EndCondition>; 3]; 2] {
        use sepika_core::model::EndCondition;
        let mut rotations = [[Some(EndCondition::Fixed); 3]; 2];
        for (dof, k_theta) in self.end_releases() {
            if dof % 6 >= 3 {
                rotations[dof / 6][dof % 6 - 3] = Some(if k_theta == 0. {
                    EndCondition::Pinned
                } else {
                    EndCondition::SemiRigid { k_theta }
                });
            }
        }
        if !(self.j > 0. && self.g > 0.) {
            for end in &mut rotations {
                end[0] = None;
            }
        }
        rotations
    }

    pub(crate) fn end_releases(&self) -> SmallVec<[(usize, f64); 6]> {
        if let Some(ends) = self.post_restraints {
            return ends
                .into_iter()
                .flatten()
                .enumerate()
                .filter(|&(k, fixed)| !fixed && (k % 6 != 3 || self.j > 0. && self.g > 0.))
                .map(|(k, _)| (k, 0.))
                .collect();
        }
        let mut releases: SmallVec<[(usize, f64); 6]> =
            crate::frame::prismatic::resolve_end_releases(
                &self.end_cond,
                self.torsion_release,
                self.j > 0. && self.g > 0.,
            )
            .into_iter()
            .map(|r| (r.dof, r.spring))
            .collect();
        for (side, end) in self.rotations.iter().enumerate() {
            for (axis, &condition) in end.iter().enumerate() {
                let Some(condition) = condition else { continue };
                let dof = side * 6 + 3 + axis;
                releases.retain(|(d, _)| *d != dof);
                if axis == 0 && !(self.j > 0. && self.g > 0.) {
                    continue;
                }
                if let Some(k) = crate::frame::rotation_spring(condition, false) {
                    releases.push((dof, k));
                }
            }
        }
        if let Some((side, k)) = self.column_base {
            let start = side * 6;
            releases.retain(|(dof, _)| *dof != start + 4 && *dof != start + 5);
            for (i, v) in k.bending_nmm_rad.into_iter().enumerate() {
                releases.push((start + 4 + i, v));
            }
        }
        releases
    }

    /// 剛域長を可撓長が正に残る範囲へ解決した値 (λi, λj)。
    ///
    /// 合計が部材長以上になる場合は剛域なしとして扱う。
    pub(crate) fn rigid_lengths(&self) -> (f64, f64) {
        crate::frame::rigid_arm::resolve_lengths(
            self.rigid.rigid_length_i(),
            self.rigid.rigid_length_j(),
            self.length,
        )
    }

    pub(crate) fn local_stiffness_flex(&self) -> LocalMat {
        let k_raw = self.local_stiffness_flex_raw();
        self.condense_end_springs(&k_raw)
    }

    /// 局所 y, z 変位ごとの剛体アーム長 \[mm\]。各組は i, j 端順。
    pub fn bending_arms_mm(&self) -> [[f64; 2]; 2] {
        crate::frame::rigid_arm::resolved_arms_mm(&self.rigid, self.length)
    }

    pub(crate) fn transform_flex_stiffness(&self, k: &LocalMat) -> LocalMat {
        crate::frame::rigid_arm::transform_by_axis(k, self.bending_arms_mm())
    }

    /// 局所 y, z 変位ごとの可撓長 \[mm\]。
    pub fn flex_lengths_mm(&self) -> [f64; 2] {
        crate::frame::rigid_arm::flexible_lengths_mm(&self.rigid, self.length)
    }

    pub(crate) fn flex_shear_factors(&self) -> [f64; 2] {
        let [ly, lz] = self.flex_lengths_mm();
        let [eiz, eiy, gay, gaz, ..] = self.rigidities();
        [
            bending_shear_factor(eiz, gay, ly),
            bending_shear_factor(eiy, gaz, lz),
        ]
    }

    pub(crate) fn local_stiffness_flex_raw(&self) -> LocalMat {
        if self.length <= STIFFNESS_LENGTH_LIMIT_MM {
            return LocalMat::zeros(12);
        }
        let [phiz, phiy] = self.flex_shear_factors();
        self.local_stiffness_with_shear_factors(phiz, phiy, self.flex_lengths_mm())
    }

    /// 節点自由度ベースの局所剛性 12×12（剛域変換・端部条件を適用済み）。
    pub fn local_stiffness(&self) -> LocalMat {
        self.local_stiffness_cache
            .get_or_init(|| self.transform_flex_stiffness(&self.local_stiffness_flex()))
            .clone()
    }
}
