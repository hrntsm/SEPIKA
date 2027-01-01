//! 要素（部材）の型。
//!
//! - [`ElementKind`] — 要素種別（梁・壁・ブレース・ダンパー等）。
//! - [`ForceRegime`] — 柱・大梁の非線形解析方式。
//! - [`LocalAxis`] — 部材ローカル軸の基準ベクトル。
//! - [`EndCondition`] — 部材端の接合条件。
//! - [`ZoneSource`] — 剛域長の出所（自動／手動）。
//! - [`RigidZone`] — 部材端の剛域（剛域長・フェイス距離）。
//! - [`ElementData`] — 要素の永続化データ。

use super::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ElementKind {
    Beam,
    Wall,
    PanelZone,
    /// 一般ブレース（軸材。軸剛性のみのトラス要素。材料力学）。
    /// 剛性は軸剛性のみのトラス要素（KB=E·A/L）で評価する。
    /// K 型ブレースの重量配分規則（`LoadCfg::k_brace_rule`）の適用対象。
    Brace,
    /// 節点バネ要素（ばね要素の変形と自由度。構造力学）。
    ///
    /// 部材の変形と自由度の考え方では、節点バネは θX=―（非考慮）、
    /// θY=○, θZ=○, γY=○, γZ=○, δX=○。すなわちねじり以外の曲げ・せん断・
    /// 軸方向の変形成分を独立なバネ剛性として持ちうる 2 節点要素。
    /// 各自由度のバネ定数は `ElementData::spring` に保持する（局所軸 6 成分）。
    NodalSpring,
    /// 制振ダンパー要素（各制振部材の力学モデル）。
    /// 2 節点の軸方向要素で、マクスウェル要素（バネ Kd と粘性ダッシュポットの直列）等で
    /// モデル化する。減衰要素の要素力は節点力として運動方程式へ与えられ、特性は
    /// `Model::damper_attrs` に要素 ID と対で保持する。
    Damper,
}

impl ElementKind {
    /// 床・壁の物理的な主架構支持材を表す解析種別。用途・節点数・幾何の条件は呼出側で判定する。
    pub fn is_primary_frame_support(self) -> bool {
        self == Self::Beam
    }

    /// 自重の柱梁接続・仕上げ・被覆を扱う線材種別か（ブレースを除く）。
    pub fn is_weight_frame(self) -> bool {
        self == Self::Beam
    }

    /// 剛性の算定に断面（`ElementData::section`）の割当が必須な要素種別か。
    /// 断面・材料の未割当を検出する検査は、必ず本判定で対象を絞ること。
    ///
    /// **材料は断面が持つ**（`Section::material`）ため、部材に要るのは断面の割当
    /// だけである。断面が材料を持たない場合も剛性を作れないので、検査は「断面が
    /// 割り当てられているか」と「その断面が材料を持つか」の 2 段になる
    /// （`Model::element_material`）。
    ///
    /// 必須なのは線材（柱・梁・ブレース）と
    /// 壁要素で、断面諸元と材料定数から剛性を作るため、いずれかが
    /// 未割当だとゼロ剛性となり解析が成立しない。
    ///
    /// 一方、次の要素は断面を持たないのが正常な状態であり、未割当として
    /// 扱ってはならない。
    /// - 仕口パネル（`PanelZone`）: 剛性は取り付く柱・梁の断面諸元と柱材料から求める。
    ///   準備計算が自動生成するため、未割当として警告すると生成数だけ
    ///   警告が並び、本当に割当が漏れている部材が埋もれる。
    /// - 節点バネ（`NodalSpring`）: 剛性は `ElementData::spring`（局所軸 6 成分）。
    /// - 制振ダンパー（`Damper`）: 特性は `Model::damper_attrs` に持つ。
    ///
    /// 要素種別を追加したときに扱いを決め忘れないよう、網羅 `match` で書く
    /// （ワイルドカードを使わない）。
    pub fn requires_section_and_material(self) -> bool {
        match self {
            ElementKind::Beam | ElementKind::Brace | ElementKind::Wall => true,
            ElementKind::PanelZone | ElementKind::NodalSpring | ElementKind::Damper => false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ForceRegime {
    Fiber,
    ConcentratedSpring,
    /// 方式省略。断面用途が決まった段階で解決する。
    #[default]
    #[serde(skip)]
    ByRole,
}

impl ForceRegime {
    fn is_by_role(&self) -> bool {
        *self == Self::ByRole
    }
}

impl Model {
    /// 柱・梁の明示指定を優先する。用途未設定の線材だけ実材軸の向きで補う。
    pub fn member_force_regime(&self, elem: &ElementData) -> ForceRegime {
        use ForceRegime::{ByRole, ConcentratedSpring, Fiber};
        match elem.kind {
            ElementKind::Brace => ConcentratedSpring,
            ElementKind::Beam if elem.force_regime != ByRole => elem.force_regime,
            ElementKind::Beam => match self.element_section(elem).and_then(|s| s.frame_use) {
                Some(FrameSectionUse::Column | FrameSectionUse::Post) => Fiber,
                Some(FrameSectionUse::Girder | FrameSectionUse::Beam) => ConcentratedSpring,
                _ if crate::geom::axis_dominates(crate::geom::element_axis(self, elem), 2) => Fiber,
                _ => ConcentratedSpring,
            },
            _ => Fiber,
        }
    }
}

fn deserialize_force_regime<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<ForceRegime, D::Error> {
    use serde::de::{Error, IntoDeserializer, Visitor};
    use serde::Deserialize;

    struct Name;
    impl Visitor<'_> for Name {
        type Value = ForceRegime;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("Fiber or ConcentratedSpring")
        }

        fn visit_str<E: Error>(self, name: &str) -> Result<ForceRegime, E> {
            ForceRegime::deserialize(name.into_deserializer())
        }
    }

    de.deserialize_str(Name)
}

fn deserialize_element_kind<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<ElementKind, D::Error> {
    use serde::de::{Error, IntoDeserializer, Visitor};
    use serde::Deserialize;

    struct NamedKind;
    impl<'de> Visitor<'de> for NamedKind {
        type Value = ElementKind;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("an element kind name")
        }

        fn visit_str<E: Error>(self, name: &str) -> Result<ElementKind, E> {
            ElementKind::deserialize(name.into_deserializer())
        }
    }

    de.deserialize_str(NamedKind)
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LocalAxis {
    pub ref_vector: [f64; 3],
}

impl Model {
    /// 二節点要素の局所基底と梁実材軸の必須入力を検証する。失敗は部材 ID と理由を返す。
    /// 零長の節点ばねは単位回転を用いる。
    pub fn validate_local_frames(&self) -> Result<(), String> {
        for element in &self.elements {
            self.validate_element_local_frame(element)?;
        }
        Ok(())
    }

    /// 1 要素の局所基底と実材軸の必須入力を検証する。失敗は部材 ID と理由を返す。
    pub fn validate_element_local_frame(&self, element: &ElementData) -> Result<(), String> {
        let beam_ends = self.primary_frame_axis_ends(element)?;
        if beam_ends.is_some() && self.element_material(element).is_none() {
            return Err(format!(
                "部材 ID {} i/j端の材料: 未指定または参照先がありません",
                element.id.0
            ));
        }
        if matches!(element.kind, ElementKind::PanelZone | ElementKind::Wall)
            || element.nodes.len() != 2
        {
            return Ok(());
        }
        let (Some(i), Some(j)) = (
            self.nodes.get(element.nodes[0].index()),
            self.nodes.get(element.nodes[1].index()),
        ) else {
            return Ok(());
        };
        let [p_i, p_j] = beam_ends.unwrap_or([i.coord, j.coord]);
        if element.kind == ElementKind::NodalSpring && crate::geom::vec3::dist(p_i, p_j) < 1e-9 {
            return Ok(());
        }
        crate::geom::vec3::local_frame_axes(p_i, p_j, element.local_axis.ref_vector)
            .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", element.id.0))?;
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum EndCondition {
    Fixed,
    Pinned,
    SemiRigid { k_theta: f64 },
}

/// 梁（水平材）のねじり剛性の扱い（建物一律のモデル化方針）。
///
/// 日本の一貫計算プログラムでは、床と一体になる大梁のねじり剛性を設計上
/// 期待しないのが通例のため、既定は「i 端のねじれを解放する」とする。
/// 判定と例外（解放すると材軸まわり回転が浮く節点がある部材は解放しない）は
/// `sepika_element::frame::beam::i_end_torsion_release` を参照。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum GirderTorsionMode {
    /// 水平材の i 端ねじれをピン（解放）とし、梁のねじり剛性を期待しない（既定）。
    #[default]
    ReleaseIEnd,
    /// ねじり剛性 GJ/L を両端で保持する。ねじりで釣り合わせるモデル化で用いる。
    Keep,
}

/// 仕口パネル（柱梁接合部パネル）のモデル化（建物一律のモデル化方針）。
///
/// 有効にすると、S 造の柱梁接合節点へ仕口パネル要素を設け、
/// 接合部のせん断変形を解析へ反映する。
/// 検定は本設定によらず実行する。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PanelZoneMode {
    /// 仕口パネルをモデル化する（既定）。
    #[default]
    Model,
    /// 仕口パネルをモデル化しない。
    None,
}

impl PanelZoneMode {
    /// モデル化が有効か。
    pub fn is_enabled(self) -> bool {
        matches!(self, PanelZoneMode::Model)
    }
}

/// 剛域長の出所。Auto は再算定で上書きされる、Manual は保護される。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ZoneSource {
    Auto,
    RequiresManual,
    Manual,
}

/// 部材端の剛域（接合部の有限寸法）。可とう長 L' = L − 剛体アーム長。
/// 力学計算は sc-element 側。ここではモデルに保持・永続化するデータ。
///
/// **次の 3 つは別概念**。
/// - `length_i/j`: 剛域の自動算定・手動指定による剛域長 `λ = Lf − D_self/4`。
///   壁の考慮など、モデル化の設定によって変わりうる。
/// - `panel_offset_i/j`: 仕口パネルを設けた接合部で、部材がパネル面まで離れて
///   接合することによるオフセット。部材配置から決まる幾何量。
/// - `face_i/j`: 断面算定・危険断面位置に使うフェース距離。通常は直交部材の最大せいの半分。
///   剛域長の設定には左右されない。
///
/// 剛性計算に効く**剛体アームの長さ**は [`Self::rigid_length_i`] /
/// [`Self::rigid_length_j`] で取る。剛域長とパネルオフセットの大きい方になる。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RigidZone {
    /// 局所 z 方向変位の剛域長 [mm]（i, j）。未指定なら局所 y 方向と共通。
    pub local_z_mm: Option<[f64; 2]>,
    /// 局所 z 変位の出所。省略時は y と共通。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub local_z_source: Option<[ZoneSource; 2]>,
    pub length_i: f64,
    pub length_j: f64,
    pub source_i: ZoneSource,
    pub source_j: ZoneSource,
    /// i端の危険断面フェース距離 `[mm]`。
    ///
    /// **`None` は「まだ算定していない」を表す**（直交材がなくフェース距離が
    /// 0 の端は `Some(0.0)`）。
    ///
    /// 値を埋めるのは `sepika_element::frame::beam::apply_auto_rigid_zones`（解析の各入口が
    /// 呼ぶ）。キャッシュを当てにできない場所からは、幾何そのものを返す
    /// [`crate::face_distance::face_distances`] を直接使うこと。
    ///
    /// 読み出しは [`Self::face_i_or_zero`]（表示用）と
    /// [`Self::clear_span_from`]（計算用）を使うこと。
    #[serde(default)]
    pub face_i: Option<f64>,
    /// j端の危険断面フェース距離 `[mm]`。意味は `face_i` と同様。
    #[serde(default)]
    pub face_j: Option<f64>,
    /// 仕口パネル分のオフセット `[mm]`（i 端）。パネルがない端は 0。
    ///
    /// 剛域長 `length_i` とは**別に保持する**。剛域の自動算定
    /// （`apply_auto_rigid_zones`）は `Auto` 端の `length_i` を無条件に再算定するため、
    /// 同じ場所へ入れると解析経路によってオフセットが消える。
    #[serde(default)]
    pub panel_offset_i: f64,
    /// 仕口パネル分のオフセット `[mm]`（j 端）。意味は `panel_offset_i` と同様。
    #[serde(default)]
    pub panel_offset_j: f64,
}

impl Default for RigidZone {
    fn default() -> Self {
        Self {
            local_z_mm: None,
            local_z_source: None,
            length_i: 0.0,
            length_j: 0.0,
            source_i: ZoneSource::Auto,
            source_j: ZoneSource::Auto,
            face_i: None,
            face_j: None,
            panel_offset_i: 0.0,
            panel_offset_j: 0.0,
        }
    }
}

impl RigidZone {
    pub fn sources(&self) -> [[ZoneSource; 2]; 2] {
        let y = [self.source_i, self.source_j];
        [y, self.local_z_source.unwrap_or(y)]
    }
    pub fn set_sources(&mut self, [y, z]: [[ZoneSource; 2]; 2]) {
        [self.source_i, self.source_j] = y;
        self.local_z_source = (y != z).then_some(z);
    }
    pub fn local_z_lengths_mm(&self) -> [f64; 2] {
        self.local_z_mm.unwrap_or([self.length_i, self.length_j])
    }

    /// 局所 y, z 方向変位の順に、仕口偏心を含めた両端のアーム長 [mm] を返す。
    pub fn bending_arms_mm(&self) -> [[f64; 2]; 2] {
        let y = [self.rigid_length_i(), self.rigid_length_j()];
        let z = self.local_z_mm.map_or(y, |[i, j]| {
            [i.max(self.panel_offset_i), j.max(self.panel_offset_j)]
        });
        [y, z]
    }

    /// 方向別または手動の剛域で、各方向の可撓長が正に残ることを確認する。
    pub fn validate_bending_arms(&self, length_mm: f64, id: ElemId) -> Result<(), String> {
        if self.local_z_mm.is_none()
            && !self
                .sources()
                .iter()
                .flatten()
                .any(|s| *s == ZoneSource::Manual)
        {
            return Ok(());
        }
        if [self.length_i, self.length_j]
            .into_iter()
            .chain(self.local_z_lengths_mm())
            .any(|x| !x.is_finite() || x < 0.)
            || self
                .bending_arms_mm()
                .iter()
                .any(|[i, j]| length_mm - i - j <= 1e-9 * length_mm)
        {
            return Err(format!(
                "部材 ID {} の方向別剛域長は非負の有限値で、各方向に可撓部が必要です",
                id.0
            ));
        }
        Ok(())
    }

    pub fn has_distinct_arms(&self) -> bool {
        let [y, z] = self.bending_arms_mm();
        y != z
    }

    /// i 端の柱フェース距離 `[mm]`。**未算定は 0 として扱う**。
    ///
    /// 一覧表示・図など、未算定でも破綻しない用途にだけ使うこと。計算には
    /// [`Self::clear_span_from`] を使い、未算定を検出できるようにする。
    pub fn face_i_or_zero(&self) -> f64 {
        self.face_i.unwrap_or(0.0)
    }

    /// j 端の柱フェース距離 `[mm]`。意味は [`Self::face_i_or_zero`] と同様。
    pub fn face_j_or_zero(&self) -> f64 {
        self.face_j.unwrap_or(0.0)
    }

    /// 材軸長 [mm] から、材端フェースの (全長比 ξ, i端からの距離 [mm]) を i/j 順で返す。
    /// 未算定、材軸外、または全長比で実材端と区別できない内部フェースは `None`。
    pub fn face_stations(&self, length_mm: f64) -> [Option<(f64, f64)>; 2] {
        if !length_mm.is_finite() || length_mm <= 0.0 {
            return [None; 2];
        }
        let distances = [self.face_i, self.face_j];
        std::array::from_fn(|side| {
            let distance = distances[side];
            let distance_mm = distance.filter(|d| (0.0..=length_mm).contains(d))?;
            let x_mm = if side == 0 {
                distance_mm
            } else {
                length_mm - distance_mm
            };
            // j端フェースがi側にある場合は、1−距離/材長ではi端付近で桁落ちする。
            let xi = if side == 1 && distance_mm <= length_mm * 0.5 {
                1.0 - distance_mm / length_mm
            } else {
                x_mm / length_mm
            };
            if distance_mm > 0.0 && distance_mm < length_mm && !(xi > 0.0 && xi < 1.0) {
                return None;
            }
            Some((xi, x_mm))
        })
    }

    /// 節点間長 `geom_len` から両端の柱フェース距離を差し引いた**内法長** `[mm]`。
    ///
    /// 両端とも算定済みのときだけ `Some` を返す。未算定（`None`）のまま
    /// 節点間長で代用すると、RC 梁の自重・終局耐力が過大になるため、
    /// 呼び出し側に未算定を気づかせる。負にはならないよう 0 で下限を切る。
    pub fn clear_span_from(&self, geom_len: f64) -> Option<f64> {
        let (fi, fj) = (self.face_i?, self.face_j?);
        Some((geom_len - fi - fj).max(0.0))
    }

    /// 柱フェース距離が両端とも算定済みか。
    pub fn faces_computed(&self) -> bool {
        self.face_i.is_some() && self.face_j.is_some()
    }

    /// 節点間長から両端の剛体アーム長を控除した値 `[mm]`。ゼロ・負の値もそのまま返す。
    pub fn raw_flexible_length_mm(&self, geom_len_mm: f64) -> f64 {
        geom_len_mm - self.rigid_length_i() - self.rigid_length_j()
    }

    /// 両端の剛体アーム長を控除した可撓長 `[mm]`。
    /// 控除後が 1e-6 mm を超えない場合は節点間長を返す。
    pub fn flexible_length_from(&self, geom_len: f64) -> f64 {
        let net = self.raw_flexible_length_mm(geom_len);
        if net > 1e-6 {
            net
        } else {
            geom_len
        }
    }

    /// i 端の剛体アーム長 `[mm]`（剛域長と仕口パネル分オフセットの大きい方）。
    ///
    /// 可撓長の控除・剛域変換・せん断降伏の内法高さ・座屈長さの剛度比は、
    /// いずれもこの値を用いる。
    pub fn rigid_length_i(&self) -> f64 {
        self.length_i.max(self.panel_offset_i)
    }

    /// j 端の剛体アーム長 `[mm]`。意味は [`Self::rigid_length_i`] と同様。
    pub fn rigid_length_j(&self) -> f64 {
        self.length_j.max(self.panel_offset_j)
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ElementData {
    pub id: ElemId,
    #[serde(deserialize_with = "deserialize_element_kind")]
    pub kind: ElementKind,
    pub nodes: SmallVec<[NodeId; 8]>,
    pub section: Option<SectionId>,
    pub local_axis: LocalAxis,
    pub end_cond: [EndCondition; 2],
    /// 通常の柱・梁の非線形解析方式。省略時は用途に従う。
    #[serde(
        default,
        deserialize_with = "deserialize_force_regime",
        skip_serializing_if = "ForceRegime::is_by_role"
    )]
    pub force_regime: ForceRegime,
    /// 部材端の剛域。
    #[serde(default)]
    pub rigid_zone: RigidZone,
    /// 塑性化領域長さ Lp `[mm]`（None = 塑性化域を考慮しない）。
    #[serde(default)]
    pub plastic_zone: Option<f64>,
    /// 節点バネ要素（`ElementKind::NodalSpring`）の局所軸バネ定数
    /// `[kx, ky, kz, krx, kry, krz]`（軸[N/mm]・せん断[N/mm]・回転[N·mm/rad]）。
    /// 部材の変形と自由度の一般的な取り扱い（構造力学）では、節点バネは
    /// ねじり（θX）を非考慮とするのが既定だが、本実装では全 6 成分を入力可能とし、
    /// `krx` を明示的に 0 とすることで既定挙動に合わせる（入力で 0 以外も指定できる）。
    /// `None` は他要素種別、またはバネ定数未指定（剛性ゼロ扱い）。
    #[serde(default)]
    pub spring: Option<[f64; 6]>,
    /// 基準端からの全体座標XYZ偏心 `[mm]`。i端・j端の順で、各成分は有限値を要する。
    #[serde(deserialize_with = "super::beam_placement::deserialize_end_offsets")]
    pub end_offsets_mm: [[f64; 3]; 2],
}

impl ElementData {
    /// 部材荷重の対象種別・節点数を満たすか。節点参照と材長は別途検証する。
    pub fn is_member_load_target(&self) -> bool {
        matches!(self.kind, ElementKind::Beam | ElementKind::Brace) && self.nodes.len() == 2
    }

    /// 主架構線材は異なる2節点を必要とし、不正時は入力列を含む診断を返す。
    pub fn validate_frame_node_count(&self) -> Result<(), crate::error::CoreError> {
        if matches!(self.kind, ElementKind::Beam | ElementKind::Brace)
            && (self.nodes.len() != 2 || self.nodes[0] == self.nodes[1])
        {
            return Err(crate::error::CoreError::InvalidInput(format!(
                "ElemId({}): kind={:?}, 実節点数={}, 期待節点数=2（異なる2節点が必要）, 入力NodeId列={:?}",
                self.id.0, self.kind, self.nodes.len(), self.nodes
            )));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame_gen::{frame_model, FrameSpec};

    #[test]
    fn test_effective_clear_span_falls_back_when_non_positive() {
        for (length_i, net_mm, expected_mm) in [
            (2000.0, -500.0, 3000.0),
            (1500.0, 0.0, 3000.0),
            (1200.0, 300.0, 300.0),
        ] {
            let zone = RigidZone {
                length_i,
                length_j: 1500.0,
                ..Default::default()
            };
            assert_eq!(zone.raw_flexible_length_mm(3000.0), net_mm);
            assert_eq!(zone.flexible_length_from(3000.0), expected_mm);
        }

        let zone = RigidZone {
            panel_offset_j: 1e-6,
            ..Default::default()
        };
        assert_eq!(zone.raw_flexible_length_mm(2e-6), 1e-6);
        assert_eq!(zone.flexible_length_from(2e-6), 2e-6);
    }

    #[test]
    fn 部材荷重の対象は二節点の梁とブレースに限る() {
        let mut member = frame_model(&FrameSpec::default())
            .unwrap()
            .elements
            .remove(0);
        member.kind = ElementKind::Beam;
        assert!(member.is_member_load_target());
        member.kind = ElementKind::Brace;
        assert!(member.is_member_load_target());
        member.kind = ElementKind::Wall;
        assert!(!member.is_member_load_target());
        member.kind = ElementKind::Beam;
        member.nodes.pop();
        assert!(!member.is_member_load_target());
    }
}
