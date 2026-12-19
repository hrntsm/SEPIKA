//! 同じ断面と強度条件で単純降伏バネとマルチファイバーを比較する。
use super::{
    build_surface, m_phi_curve, m_theta_curve, plastic_fibers, slice_at_n, MnSurface, PlasticFiber,
    StrengthParams, YieldModelKind,
};
use sepika_core::error::RebarGeometryError;
use sepika_core::section_shape::SectionShape;

/// 断面選択時の塑性化領域長さ Lp [mm]。
pub fn initial_lp_mm(shape: &SectionShape) -> f64 {
    0.5 * match *shape {
        SectionShape::SteelH { height, .. }
        | SectionShape::SteelBox { height, .. }
        | SectionShape::SteelChannel { height, .. }
        | SectionShape::SteelTee { height, .. } => height,
        SectionShape::SteelAngle { leg_a, .. } => leg_a,
        SectionShape::SteelFlatBar { thick, .. } => thick,
        SectionShape::SteelRoundBar { dia, .. } => dia,
        SectionShape::SteelPipe { outer_dia, .. } => outer_dia,
        SectionShape::RcBeamRect { d, .. }
        | SectionShape::RcColumnRect { d, .. }
        | SectionShape::RcColumnCircle { d, .. } => d,
        SectionShape::RcWall { thickness, .. } | SectionShape::RcSlab { thickness } => thickness,
    }
}

/// 同じファイバ配置から求めた二つの降伏曲面。
pub struct MnComparison {
    pub simple: MnSurface,
    pub fiber: MnSurface,
    fibers: Vec<PlasticFiber>,
}

/// 材端骨格曲線の [回転角 (rad), モーメント (N·mm)]。耐力範囲外は None。
#[derive(Default)]
pub struct MThetaCurves {
    pub fiber: Option<Vec<[f64; 2]>>,
    pub simple: Option<[[f64; 2]; 3]>,
}

impl MnComparison {
    /// 経線・周方向の分割数を指定する。実配筋を生成できない場合はエラー。
    pub fn new(
        shape: &SectionShape,
        strength: &StrengthParams,
        n_alpha: usize,
        n_beta: usize,
    ) -> Result<Self, RebarGeometryError> {
        let fibers = plastic_fibers(shape, strength)?;
        let fiber = build_surface(&fibers, YieldModelKind::MultiFiber, n_alpha, n_beta);
        let simple = super::surface::simple_surface(
            (fiber.n_comp, fiber.n_tens, fiber.mp_y, fiber.mp_z),
            n_alpha,
            n_beta,
        );
        Ok(Self {
            simple,
            fiber,
            fibers,
        })
    }

    /// 軸力比（圧縮 −1、引張 +1）から軸力 [N] を返す。
    pub fn axial_force_n(&self, ratio: f64) -> f64 {
        ratio
            * if ratio >= 0.0 {
                self.fiber.n_tens
            } else {
                self.fiber.n_comp.abs()
            }
    }

    /// 軸力 [N] における単純降伏バネの My・Mz 軸上の耐力 [N·mm]。
    pub fn simple_limits(&self, n_target: f64) -> Option<[f64; 2]> {
        let n_ref = if n_target >= 0.0 {
            self.simple.n_tens
        } else {
            self.simple.n_comp.abs()
        }
        .max(1.0);
        let scale = 1.0 - n_target.abs() / n_ref;
        (scale > 0.0).then_some([self.simple.mp_y * scale, self.simple.mp_z * scale])
    }

    /// 単純降伏バネの一定軸力 [N] に対する [My, Mz] 点列 [N·mm]。軸耐力以上は空。
    pub fn simple_slice(&self, n_target: f64, n_pts: usize) -> Vec<[f64; 2]> {
        let Some([my_nmm, mz_nmm]) = self.simple_limits(n_target) else {
            return Vec::new();
        };
        (0..n_pts)
            .map(|k| {
                let angle = std::f64::consts::TAU * k as f64 / n_pts as f64;
                [my_nmm * angle.cos(), mz_nmm * angle.sin()]
            })
            .collect()
    }

    /// 軸力 [N] 一定のマルチファイバーの [My, Mz] 点列 [N·mm]。
    pub fn fiber_slice(&self, n_target: f64, n_pts: usize) -> Vec<[f64; 2]> {
        slice_at_n(&self.fibers, n_target, n_pts)
    }

    /// 一定軸力 [N]、内法スパンと塑性化領域長さ [mm] での骨格曲線。bend_dir_z が偽なら My。
    pub fn m_theta(
        &self,
        n_target: f64,
        span_mm: f64,
        lp_mm: f64,
        bend_dir_z: bool,
    ) -> MThetaCurves {
        let (ky, kz) = if bend_dir_z { (0.0, 1.0) } else { (1.0, 0.0) };
        let Some(fc) = m_phi_curve(&self.fibers, ky, kz, n_target, 60) else {
            return MThetaCurves::default();
        };
        let fiber = m_theta_curve(&fc, span_mm, lp_mm);
        let simple = self.simple_limits(n_target).and_then(|limits| {
            let m_lim = limits[usize::from(bend_dir_z)];
            if m_lim <= 0.0 {
                return None;
            }
            let theta_y = m_lim * span_mm / (6.0 * fc.ei0.max(1.0));
            let theta_max = fiber
                .last()
                .map(|p| p[0])
                .unwrap_or(theta_y * 3.0)
                .max(theta_y);
            Some([[0.0, 0.0], [theta_y, m_lim], [theta_max, m_lim]])
        });
        MThetaCurves {
            fiber: Some(fiber),
            simple,
        }
    }
}
