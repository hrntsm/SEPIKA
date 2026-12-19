//! 弾性剛性行列 12×12 の構築。

use super::element::BeamElement;
use crate::behavior::LocalMat;
use crate::frame::prismatic::bending_shear_factor;
use sepika_core::model::EndCondition;
use smallvec::SmallVec;

impl BeamElement {
    pub fn local_stiffness_raw(&self) -> LocalMat {
        let l = self.length;
        if l < 1e-12 {
            return LocalMat::zeros(12);
        }
        let [phiz, phiy] = self.bending_shear_factors(l);
        self.local_stiffness_with_shear_factors(phiz, phiy, [l, l])
    }

    pub(super) fn bending_shear_factors(&self, l: f64) -> [f64; 2] {
        [
            bending_shear_factor(self.e * self.iz, self.g * self.as_y, l),
            bending_shear_factor(self.e * self.iy, self.g * self.as_z, l),
        ]
    }

    pub(crate) fn flexible_mass(&self, total_rotation_reference: bool) -> LocalMat {
        crate::frame::prismatic::by_plane(self.bending_arms_mm(), |[i, j]| {
            let length_mm = self.length - i - j;
            let [phi_z, phi_y] = self.mass_shear_factors(length_mm);
            crate::frame::prismatic::consistent_mass_timoshenko(
                self.mass_properties,
                length_mm,
                if total_rotation_reference { 0. } else { phi_z },
                phi_y,
            )
        })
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
        let (e, g, a, iy, iz, jj, l) = (
            self.e,
            self.g,
            self.a,
            self.iy,
            self.iz,
            self.j,
            self.length,
        );
        let az = e * iz / ((1.0 + phiz) * ly * ly * ly);
        let ay = e * iy / ((1.0 + phiy) * lz * lz * lz);

        let mut k = LocalMat::zeros(12);
        let mut s = |i: usize, j: usize, v: f64| {
            k.set(i, j, v);
            if i != j {
                k.set(j, i, v);
            }
        };

        s(0, 0, e * a / l);
        s(6, 6, e * a / l);
        s(0, 6, -e * a / l);
        let torsion = if jj == 0.0 { 0.0 } else { g * jj / l };
        s(3, 3, torsion);
        s(9, 9, torsion);
        s(3, 9, -torsion);

        s(1, 1, 12.0 * az);
        s(7, 7, 12.0 * az);
        s(1, 7, -12.0 * az);
        s(1, 5, 6.0 * az * ly);
        s(1, 11, 6.0 * az * ly);
        s(5, 7, -6.0 * az * ly);
        s(7, 11, -6.0 * az * ly);
        s(5, 5, (4.0 + phiz) * az * ly * ly);
        s(11, 11, (4.0 + phiz) * az * ly * ly);
        s(5, 11, (2.0 - phiz) * az * ly * ly);

        s(2, 2, 12.0 * ay);
        s(8, 8, 12.0 * ay);
        s(2, 8, -12.0 * ay);
        s(2, 4, -6.0 * ay * lz);
        s(2, 10, -6.0 * ay * lz);
        s(4, 8, 6.0 * ay * lz);
        s(8, 10, 6.0 * ay * lz);
        s(4, 4, (4.0 + phiy) * ay * lz * lz);
        s(10, 10, (4.0 + phiy) * ay * lz * lz);
        s(4, 10, (2.0 - phiy) * ay * lz * lz);

        k
    }

    pub(crate) fn apply_rigid_zone_transform(
        &self,
        k_flex: &LocalMat,
        li: f64,
        lj: f64,
    ) -> LocalMat {
        crate::frame::rigid_arm::transform_stiffness(k_flex, li, lj)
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
        if [self.rigid.source_i, self.rigid.source_j]
            .contains(&sepika_core::model::ZoneSource::RequiresManual)
        {
            return Err(format!(
                "部材 ID {} は直交材の局所 y・z 方向への投影が等しいため剛域長の手動指定が必要です",
                self.id.0
            ));
        }
        if let Some(z) = self.rigid.local_z_mm {
            let y = [self.rigid.length_i, self.rigid.length_j];
            if y.into_iter().chain(z).any(|x| !x.is_finite() || x < 0.)
                || self
                    .rigid
                    .bending_arms_mm()
                    .iter()
                    .any(|[i, j]| self.length - i - j <= 1e-9 * self.length)
            {
                return Err(format!(
                    "部材 ID {} の方向別剛域長は非負の有限値で、各方向に可撓部が必要です",
                    self.id.0
                ));
            }
        }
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

    pub(crate) fn end_releases(&self) -> SmallVec<[(usize, f64); 6]> {
        const ROT_DOFS: [(usize, usize); 6] = [(3, 0), (4, 0), (5, 0), (9, 1), (10, 1), (11, 1)];

        let released_spring = |cond: &EndCondition| -> Option<f64> {
            match cond {
                EndCondition::Fixed => None,
                EndCondition::Pinned => Some(0.0),
                EndCondition::SemiRigid { k_theta } => Some(*k_theta),
            }
        };

        let has_torsion = self.j > 0.0 && self.g > 0.0;

        let mut released: SmallVec<[(usize, f64); 6]> = SmallVec::new();
        for &(r, end) in ROT_DOFS.iter() {
            let is_torsion = r == 3 || r == 9;
            let spring = match released_spring(&self.end_cond[end]) {
                Some(ks) => Some(ks),
                None if is_torsion && self.torsion_release[end] => Some(0.0),
                None => None,
            };
            let Some(ks) = spring else { continue };
            if is_torsion && !has_torsion {
                continue;
            }
            released.push((r, ks));
        }

        released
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

    pub(crate) fn local_stiffness_flex_rc_reference(&self) -> LocalMat {
        self.condense_end_springs(&self.local_stiffness_flex_rc_reference_raw())
    }

    pub(crate) fn local_stiffness_flex_rc_reference_raw(&self) -> LocalMat {
        let (li, lj) = self.rigid_lengths();
        let l = self.length - li - lj;
        assert!(
            l.is_finite() && l > 0.0,
            "RC基準の柔部材長は正の有限値が必要です"
        );
        let mut beam = self.clone();
        beam.length = l;

        beam.a = self.a * (l / self.length);
        beam.j = self.j * (l / self.length);
        let [_, phi_y] = beam.bending_shear_factors(l);
        beam.local_stiffness_with_shear_factors(0.0, phi_y, [l, l])
    }

    pub(crate) fn bending_arms_mm(&self) -> [[f64; 2]; 2] {
        self.rigid
            .bending_arms_mm()
            .map(|[i, j]| crate::frame::rigid_arm::resolve_lengths(i, j, self.length).into())
    }

    pub(crate) fn transform_flex_stiffness(&self, k: &LocalMat) -> LocalMat {
        crate::frame::rigid_arm::transform_by_axis(k, self.bending_arms_mm())
    }

    fn flex_lengths_mm(&self) -> [f64; 2] {
        self.bending_arms_mm().map(|[i, j]| self.length - i - j)
    }

    pub(super) fn flex_shear_factors(&self) -> [f64; 2] {
        let [ly, lz] = self.flex_lengths_mm();
        [
            bending_shear_factor(self.e * self.iz, self.g * self.as_y, ly),
            bending_shear_factor(self.e * self.iy, self.g * self.as_z, lz),
        ]
    }

    pub(crate) fn local_stiffness_flex_raw(&self) -> LocalMat {
        if self.length <= 1e-12 {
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
