//! 荷重関連の型（節点荷重・部材荷重・荷重ケース・荷重条件など）。

use super::*;

/// 節点に作用する荷重。同一の荷重ケース内で 1 つの節点に何件でも定義できる
/// （解析では全件が加算される）。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NodalLoad {
    pub node: NodeId,
    pub values: [f64; 6],
    /// 利用者が付けた荷重の名称。空文字は無名（一覧では成分値から作った
    /// 自動ラベルで表示する）。
    pub name: String,
    /// この荷重を作ったのが準備計算か利用者か。準備計算が作った荷重は同期のたびに
    /// 再生成されるため、利用者は編集・削除できない（[`LoadSource`] を参照）。
    pub source: LoadSource,
}

/// 荷重をどこが作ったか。準備計算による自動生成分と利用者の手入力を区別し、
/// 自動同期が手入力を消さないようにする。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LoadSource {
    /// 利用者が入力した荷重。自動同期の対象外で、消えることはない。
    #[default]
    Manual,
    /// 準備計算（床荷重の分配・自重の集計）が生成した荷重。
    Auto,
    /// 同期DLのうち、物理壁版に由来する自重。階帯重量と独立に識別する。
    WallSelfWeight,
    /// Ai 分布による水平節点荷重。分配時に決めた載荷階を保持する。
    SeismicAi(StoryId),
}

impl LoadSource {
    /// 準備計算が生成した荷重か。
    pub fn is_auto(self) -> bool {
        self != Self::Manual
    }

    /// 標準地震荷重ケースに入る自動水平力の生成元か。
    pub fn is_seismic_auto(self) -> bool {
        matches!(self, Self::Auto | Self::SeismicAi(_))
    }
}

impl NodalLoad {
    /// 荷重の由来と節点を保ち、力とモーメントの全6成分に係数を掛ける。
    pub fn scale(&mut self, factor: f64) {
        self.values = self.values.map(|value| value * factor);
    }

    /// 利用者入力の節点荷重（名称なし）を作る。
    pub fn manual(node: NodeId, values: [f64; 6]) -> Self {
        Self {
            node,
            values,
            name: String::new(),
            source: LoadSource::Manual,
        }
    }

    /// 準備計算が生成する節点荷重を作る。
    pub fn auto(node: NodeId, values: [f64; 6]) -> Self {
        Self {
            node,
            values,
            name: String::new(),
            source: LoadSource::Auto,
        }
    }

    /// 準備計算が Ai 分布から算定した載荷階を保持する節点荷重を作る。
    pub fn seismic_ai(story: StoryId, node: NodeId, values: [f64; 6]) -> Self {
        Self {
            source: LoadSource::SeismicAi(story),
            ..Self::auto(node, values)
        }
    }
}

/// 部材（梁）荷重の種別。位置・強度はすべて部材ローカル x 軸（i→j）に沿った
/// 距離 `[mm]` と強度で与える。作用方向は `MemberLoad::dir`（全体座標）で指定する。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum MemberLoadKind {
    /// 中間集中荷重: i 端から距離 `a` `[mm]` の位置に大きさ `p` `[N]`。
    Point { a: f64, p: f64 },
    /// 区間分布荷重: [`a`, `b`] 区間に強度 `w1`→`w2` [N/mm] の線形分布。
    /// 等分布は `w1 == w2`、全長は `a = 0, b = L`、三角形は端の強度を 0 にする。
    Distributed { a: f64, b: f64, w1: f64, w2: f64 },
}

impl MemberLoadKind {
    /// 位置と区間を保ち、集中荷重 \[N\] または両端の分布強度 [N/mm] に係数を掛ける。
    pub fn scaled(&self, factor: f64) -> Self {
        match *self {
            Self::Point { a, p } => Self::Point { a, p: p * factor },
            Self::Distributed { a, b, w1, w2 } => Self::Distributed {
                a,
                b,
                w1: w1 * factor,
                w2: w2 * factor,
            },
        }
    }
}

mod position;
pub use position::*;

/// 部材荷重の区間指定。既定は i 端からの固定距離 `[mm]`。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum MemberLoadExtent {
    #[default]
    FixedDistance,
    Following {
        start: LoadPosition,
        end: Option<LoadPosition>,
    },
    /// 利用者入力の全長等分布。強度 [N/mm] を保持して現在材長へ追従する。
    FullLengthUniform,
}

/// 部材に作用する荷重。`dir` は全体座標系での作用方向（内部で正規化）。
/// 既定の重力方向は `[0.0, 0.0, -1.0]`。
/// 計算には有限成分と、有限かつ 1e-12 以上の平方和平方根ノルムが必要。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MemberLoad {
    /// 支持材軸から壁自重の作用線までの全体座標差 \[mm\]。
    #[serde(default)]
    pub wall_arm_mm: [f64; 3],
    pub elem: ElemId,
    pub dir: [f64; 3],
    pub kind: MemberLoadKind,
    /// 全長追従か、i 端からの固定距離 `[mm]` か。省略時は固定距離。
    #[serde(default)]
    pub extent: MemberLoadExtent,
    /// 利用者が付けた荷重の名称。空文字は無名（[`NodalLoad::name`] と同じ規約）。
    pub name: String,
    /// 準備計算が生成した荷重か（[`NodalLoad::source`] と同じ規約）。
    pub source: LoadSource,
}

impl MemberLoad {
    /// 全体座標の方向成分が有限で、平方和平方根のノルムが有限かつ 1e-12 以上か検証する。
    /// 強度によらず検査し、方向は書き換えない。
    pub fn validate_direction(&self) -> Result<(), String> {
        if !self.wall_arm_mm.iter().all(|v| v.is_finite())
            || (self.wall_arm_mm != [0.; 3]
                && (!self.source.is_auto()
                    || !matches!(self.kind, MemberLoadKind::Distributed { .. })))
        {
            return Err("壁自重の作用位置が不正です".into());
        }
        if !self.dir.iter().all(|component| component.is_finite()) {
            return Err("部材荷重の作用方向に非有限成分があります".into());
        }
        let norm = crate::geom::vec3::norm(self.dir);
        if !norm.is_finite() {
            return Err("部材荷重の作用方向のノルムが非有限です".into());
        }
        if norm < 1e-12 {
            return Err("部材荷重の作用方向のノルムが 1e-12 未満で正規化できません".into());
        }
        Ok(())
    }

    /// 利用者入力の部材荷重（名称なし）を作る。
    pub fn manual(elem: ElemId, dir: [f64; 3], kind: MemberLoadKind) -> Self {
        Self {
            elem,
            dir,
            kind,
            wall_arm_mm: [0.; 3],
            extent: MemberLoadExtent::FixedDistance,
            name: String::new(),
            source: LoadSource::Manual,
        }
    }

    /// 全長等分布を作る。材長 `[mm]` と強度 [N/mm] を与え、方向は全体座標で保持する。
    pub fn full_length_uniform(elem: ElemId, dir: [f64; 3], length_mm: f64, w: f64) -> Self {
        Self {
            extent: MemberLoadExtent::FullLengthUniform,
            ..Self::manual(
                elem,
                dir,
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: length_mm,
                    w1: w,
                    w2: w,
                },
            )
        }
    }

    /// 材長・位置 `[mm]` と作用区分を検証する。固定距離は支間内、分布は a < b が必要。
    /// 材長は有限かつ 1e-9 mm より大きく、全長追従は利用者入力の全長等分布に限る。
    pub fn validate_extent(&self, length_mm: f64) -> Result<(), String> {
        if matches!(self.extent, MemberLoadExtent::Following { .. }) && self.source.is_auto() {
            return Err("位置追従は手入力荷重に限ります".into());
        }
        if self.extent != MemberLoadExtent::FullLengthUniform {
            if !length_mm.is_finite() || length_mm <= 1e-9 {
                return Err(format!("材長 L={length_mm} mm が非有限または 1e-9 mm 以下のため荷重区間を保持できません"));
            }
            return match self.kind {
                MemberLoadKind::Point { a, .. }
                    if a.is_finite() && a >= 0.0 && a <= length_mm => Ok(()),
                MemberLoadKind::Point { a, .. } => Err(format!(
                    "集中荷重位置 a={a} mm が材長 {length_mm} mm の範囲外または非有限です"
                )),
                MemberLoadKind::Distributed { a, b, .. }
                    if a.is_finite() && b.is_finite() && a >= 0.0 && a < b && b <= length_mm => Ok(()),
                MemberLoadKind::Distributed { a, b, .. } => Err(format!(
                    "分布区間 [{a}, {b}] mm を材長 {length_mm} mm で保持できません（有限な 0≤a<b≤L が必要です）"
                )),
            };
        }
        if self.source != LoadSource::Manual {
            return Err("全長追従は利用者入力荷重にのみ指定できます".into());
        }
        if !length_mm.is_finite() || length_mm <= 1e-9 {
            return Err("全長追従の材長が非正または非有限です".into());
        }
        match self.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 }
                if a == 0.0 && b.is_finite() && b == length_mm && w1.is_finite() && w1 == w2 =>
            {
                Ok(())
            }
            _ => Err("全長追従は a=0、b=現在材長、w1=w2 の等分布が必要です".into()),
        }
    }

    /// 準備計算が生成する部材荷重を作る。
    pub fn auto(elem: ElemId, dir: [f64; 3], kind: MemberLoadKind) -> Self {
        Self {
            elem,
            dir,
            kind,
            wall_arm_mm: [0.; 3],
            extent: MemberLoadExtent::FixedDistance,
            name: String::new(),
            source: LoadSource::Auto,
        }
    }
}

/// 荷重ケースの種別。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LoadCaseKind {
    /// 固定荷重（自重・仕上げ）
    Dead,
    /// 積載荷重（架構用・長期）
    Live,
    /// 積載荷重（地震用）。地震用重量の集計にはこちらを用いる（令85条）。
    LiveSeismic,
    /// 積雪荷重
    Snow,
    /// 風荷重
    Wind,
    /// 地震荷重（自動生成された水平力など）
    Seismic,
    #[default]
    Other,
}

impl LoadCaseKind {
    /// 長期応力解析の対象となる荷重ケース種別か。
    /// 固定・積載・積雪と種別未指定 `Other` を長期として扱う。
    pub fn is_long_term(&self) -> bool {
        matches!(
            self,
            LoadCaseKind::Dead | LoadCaseKind::Live | LoadCaseKind::Snow | LoadCaseKind::Other
        )
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoadCase {
    #[serde(default)]
    /// 既定は明示入力。自動適用前の種別と利用者編集による明示化を保持する。
    pub origin: LoadCaseOrigin,
    pub id: LoadCaseId,
    pub name: String,
    pub nodal: Vec<NodalLoad>,
    /// 部材（梁）荷重。
    #[serde(default)]
    pub member: Vec<MemberLoad>,
    /// 荷重種別。フィールド無しは `Other`。
    #[serde(default)]
    pub kind: LoadCaseKind,
}

/// ケース定義の明示入力と、自動生成・自動適用前の種別を区別する。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LoadCaseOrigin {
    #[default]
    Explicit,
    Generated,
    ExplicitWithGeneratedKind(LoadCaseKind),
}

impl LoadCase {
    /// ケース定義を変えず、係数を掛けた節点荷重と部材荷重を元の順序で末尾へ追加する。
    pub fn append_scaled_loads(&mut self, source: &Self, factor: f64) {
        self.nodal
            .extend(source.nodal.iter().cloned().map(|mut load| {
                load.scale(factor);
                load
            }));
        self.member
            .extend(source.member.iter().map(|load| MemberLoad {
                kind: load.kind.scaled(factor),
                ..load.clone()
            }));
    }

    /// EX/EY は Ai 分布から自動生成される水平節点荷重の専用ケース。
    pub fn validate_standard_seismic_loads(&self) -> Result<(), String> {
        let Some(axis) = standard_seismic_case_axis(&self.name) else {
            return Ok(());
        };
        if (self.kind != LoadCaseKind::Seismic && !self.nodal.is_empty())
            || !self.member.is_empty()
            || self.nodal.iter().any(|load| {
                !load.source.is_seismic_auto()
                    || !load.values[axis].is_finite()
                    || load.values[axis] < 0.0
                    || load
                        .values
                        .iter()
                        .enumerate()
                        .any(|(d, &v)| d != axis && v != 0.0)
            })
        {
            return Err(format!(
                "荷重ケース「{}」は Ai 地震力の自動生成専用です。手入力荷重は別のケースへ移してください。",
                self.name
            ));
        }
        Ok(())
    }

    /// 明示種別を初回だけ保存し、生成に用いる種別へ更新する。
    pub fn apply_generated_kind(&mut self, kind: LoadCaseKind) {
        if self.origin == LoadCaseOrigin::Explicit && self.kind != kind {
            self.origin = LoadCaseOrigin::ExplicitWithGeneratedKind(self.kind);
        }
        self.kind = kind;
    }

    /// 自動適用前の明示種別を返す。自動作成ケースでは現在種別を返す。
    pub fn explicit_input_kind(&self) -> LoadCaseKind {
        match self.origin {
            LoadCaseOrigin::ExplicitWithGeneratedKind(kind) => kind,
            _ => self.kind,
        }
    }
    /// 手入力の節点荷重を「`nodal` 上の添字」付きで列挙する。
    /// 編集・削除コマンドは添字で対象を指すため、表示側も添字を持ち回る。
    pub fn manual_nodal(&self) -> impl Iterator<Item = (usize, &NodalLoad)> {
        self.nodal
            .iter()
            .enumerate()
            .filter(|(_, nl)| !nl.source.is_auto())
    }

    /// 手入力の部材荷重を「`member` 上の添字」付きで列挙する。
    pub fn manual_member(&self) -> impl Iterator<Item = (usize, &MemberLoad)> {
        self.member
            .iter()
            .enumerate()
            .filter(|(_, ml)| !ml.source.is_auto())
    }

    /// 通常の自動生成分だけを `auto_nodal` / `auto_member` へ入れ替える。
    /// 手入力の荷重は順序を保ったまま残す。
    ///
    /// 渡された手入力荷重の `source` は [`LoadSource::Auto`] に変更する。
    pub fn replace_auto_loads(&mut self, auto_nodal: Vec<NodalLoad>, auto_member: Vec<MemberLoad>) {
        self.nodal.retain(|nl| !nl.source.is_auto());
        self.nodal.extend(auto_nodal.into_iter().map(|mut nl| {
            if !nl.source.is_auto() {
                nl.source = LoadSource::Auto;
            }
            nl
        }));
        self.member.retain(|ml| !ml.source.is_auto());
        self.member.extend(auto_member.into_iter().map(|mut ml| {
            if !ml.source.is_auto() {
                ml.source = LoadSource::Auto;
            }
            ml
        }));
    }

    /// 通常の自動生成分が `auto_nodal` / `auto_member` と一致するか（同期の要否判定）。
    /// 手入力分は比較に含めない。
    pub fn auto_loads_match(&self, auto_nodal: &[NodalLoad], auto_member: &[MemberLoad]) -> bool {
        self.nodal
            .iter()
            .filter(|nl| nl.source.is_auto())
            .eq(auto_nodal.iter())
            && self
                .member
                .iter()
                .filter(|ml| ml.source.is_auto())
                .eq(auto_member.iter())
    }
}

/// 固定荷重（DL）の標準荷重ケース名。躯体自重（柱・梁・ブレース・壁・ダンパー・二次部材）と
/// スラブの固定荷重（仕上げ等）が解析実行前の同期アクションで自動集計される。
/// 自動集計が入れ替えるのは [`LoadSource::Auto`] の荷重だけなので、このケースへ
/// 手入力で荷重を足しても消えない。
pub const DL_CASE_NAME: &str = "DL";

/// 積載荷重（LL・架構用）の標準荷重ケース名。スラブ用途（令別表第1）の
/// 骨組用積載が自動分配される（長期骨組解析用。令85条1項）。
pub const LL_FRAME_CASE_NAME: &str = "LL(架構用)";

/// 積載荷重（LL・地震用）の標準荷重ケース名。スラブ用途（令別表第1）の
/// 地震用積載が自動分配され、地震用重量の集計に用いる（令85条1項・令88条）。
pub const LL_SEISMIC_CASE_NAME: &str = "LL(地震用)";

/// 地震荷重（X 方向・Ai 分布）の標準荷重ケース名。階の定義があるとき、
/// 解析実行前の同期アクションで水平力（Ai 分布）が自動生成される。
pub const EX_CASE_NAME: &str = "EX";

/// 地震荷重（Y 方向・Ai 分布）の標準荷重ケース名。[`EX_CASE_NAME`] の Y 方向版。
pub const EY_CASE_NAME: &str = "EY";

/// 標準地震ケース名に対応する全体水平軸（X=0、Y=1）。
pub fn standard_seismic_case_axis(name: &str) -> Option<usize> {
    match name {
        EX_CASE_NAME => Some(0),
        EY_CASE_NAME => Some(1),
        _ => None,
    }
}

/// 新規モデルにデフォルトで用意する標準荷重ケース一式
/// （DL・LL(架構用)・LL(地震用)・EX・EY。内容は空で、解析実行前の
/// 同期アクションが自動計算値を書き込む）。ID は 0 起点の連番
/// （`Model::validate` の「id == 添字」規約に従う）。
pub fn default_load_cases() -> Vec<LoadCase> {
    let make = |i: u32, name: &str, kind: LoadCaseKind| LoadCase {
        origin: Default::default(),
        id: LoadCaseId(i),
        name: name.to_string(),
        nodal: Vec::new(),
        member: Vec::new(),
        kind,
    };
    vec![
        make(0, DL_CASE_NAME, LoadCaseKind::Dead),
        make(1, LL_FRAME_CASE_NAME, LoadCaseKind::Live),
        make(2, LL_SEISMIC_CASE_NAME, LoadCaseKind::LiveSeismic),
        make(3, EX_CASE_NAME, LoadCaseKind::Seismic),
        make(4, EY_CASE_NAME, LoadCaseKind::Seismic),
    ]
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoadCombination {
    pub id: crate::ids::LoadCombinationId,
    /// 真なら応力表示に使用し、主架構の断面検定から除外する。
    #[serde(default)]
    pub display_only: bool,
    pub name: String,
    pub terms: Vec<(LoadCaseId, f64)>,
}

impl LoadCombination {
    /// 架構用の固定・積載を係数1で合わせた初期組合せ。
    pub fn frame_gravity(dl: LoadCaseId, ll: LoadCaseId) -> Self {
        Self {
            id: crate::ids::LoadCombinationId(0),
            display_only: false,
            name: "DL + LL".into(),
            terms: vec![(dl, 1.0), (ll, 1.0)],
        }
    }

    /// 連番で生成中の組合せ一覧に、指定ケースを正負の順に加えた2件を追加する。
    pub fn append_signed_pair(&self, rows: &mut Vec<Self>, case: LoadCaseId, label: &str) {
        for (sign, k) in [("+", 1.0), ("-", -1.0)] {
            let mut row = self.clone();
            row.id = crate::ids::LoadCombinationId(rows.len() as u32);
            row.name.push_str(&format!(" {sign} {label}"));
            row.terms.push((case, k));
            rows.push(row);
        }
    }
}

/// 新規モデルの標準5組合せ。[`default_load_cases`] のケースIDに対応する。
pub fn default_combinations() -> Vec<LoadCombination> {
    let base = LoadCombination::frame_gravity(LoadCaseId(0), LoadCaseId(1));
    let mut rows = vec![base.clone()];
    base.append_signed_pair(&mut rows, LoadCaseId(3), "EX");
    base.append_signed_pair(&mut rows, LoadCaseId(4), "EY");
    rows
}

/// ダンパーとしてモデル化した範囲の総重量。両端節点へ半分ずつ伝達する。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DamperSpec {
    pub elem: ElemId,
    /// 総重量 `[N]`（有限・非負）。範囲内の支持部・付加重量を含み、別モデルの支持部を除く。
    pub total_weight: f64,
}

/// K 型ブレースの重量配分規則（固定荷重の重量配分規則）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum KBraceWeightRule {
    /// 内部節点（ブレース同士のみが接続する節点）にも重量を配分する（両端 1/2）。
    #[default]
    InternalNodes,
    /// 基準節点（柱梁が接続する節点）にのみ重量を配分する。
    BaseNodesOnly,
}

/// 自重算定の付加設定（固定荷重の鉄骨重量割増率・
/// 仕上げ荷重・耐火被覆・ダンパー自重・K型ブレース配分に対応する簡易版）。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoadCfg {
    /// 地下階のない建物の地盤面標高 \[mm\]。未指定時は最下構造節点。
    #[serde(default)]
    pub ground_elevation_mm: Option<f64>,
    /// 鉄骨重量割増率 α（デフォルト 1.0）。コンクリート材（`fc` あり）には適用しない。
    /// 0 以下が入力された場合は 1.0 として扱う（本実装の規則）。
    pub steel_weight_factor: f64,
    /// 部材固有の例外的な付加線重量 [N/mm]。
    pub extra_line_weight: Vec<(ElemId, f64)>,
    /// 部材ごとの仕上げ面重量 w_f [N/mm²]。RC Column は対象外。
    /// その他の部材は鉛直材 2(b+D)、それ以外 b+2D で線重量へ換算する。
    #[serde(default)]
    pub finish_area_weight: Vec<(ElemId, f64)>,
    /// ダンパー総重量。対象部材の断面自重・要素質量・付加重量を置き換える。
    #[serde(default)]
    pub dampers: Vec<DamperSpec>,
    /// K 型ブレース（`ElementKind::Brace`）の重量配分規則。
    #[serde(default)]
    pub k_brace_rule: KBraceWeightRule,
    /// 支える床の数に応じた柱軸力算定時の積載荷重低減（令85条2項）を考慮するか。
    /// デフォルトは「低減を考慮しない」。
    #[serde(default)]
    pub live_load_reduction: bool,
}

impl Default for LoadCfg {
    fn default() -> Self {
        Self {
            ground_elevation_mm: None,
            steel_weight_factor: 1.0,
            extra_line_weight: Vec::new(),
            finish_area_weight: Vec::new(),
            dampers: Vec::new(),
            k_brace_rule: KBraceWeightRule::default(),
            live_load_reduction: false,
        }
    }
}

impl LoadCfg {
    pub(super) fn find_member_weight_ref(
        &self,
        mut matches: impl FnMut(ElemId) -> bool,
    ) -> Option<(ElemId, &'static str)> {
        self.extra_line_weight
            .iter()
            .map(|&(id, _)| (id, "部材付加線重量"))
            .chain(
                self.finish_area_weight
                    .iter()
                    .map(|&(id, _)| (id, "仕上げ面重量")),
            )
            .chain(
                self.dampers
                    .iter()
                    .map(|damper| (damper.elem, "ダンパー総重量")),
            )
            .find(|&(id, _)| matches(id))
    }

    pub(super) fn visit_member_weight_refs(&mut self, mut f: impl FnMut(&mut ElemId)) {
        for (id, _) in self
            .extra_line_weight
            .iter_mut()
            .chain(&mut self.finish_area_weight)
        {
            f(id);
        }
        for damper in &mut self.dampers {
            f(&mut damper.elem);
        }
    }

    /// 参照先が存在しない部材別重量を入力種別と部材番号付きで返す。
    /// 重量値・部材種別・ダンパー総重量の未設定は検査しない。
    pub fn validate_member_weight_refs(
        &self,
        model: &Model,
    ) -> Result<(), crate::error::CoreError> {
        if let Some((id, kind)) = self.find_member_weight_ref(|id| model.element(id).is_none()) {
            return Err(crate::error::CoreError::DanglingRef(format!(
                "{kind} -> 部材 {}",
                id.0
            )));
        }
        Ok(())
    }

    /// ダンパー総重量の値・参照・明示 Damper の指定漏れを検証する。重量は生成しない。
    pub fn validate_damper_weights(&self, model: &Model) -> Result<(), String> {
        let mut ids = std::collections::HashSet::new();
        for damper in &self.dampers {
            if !ids.insert(damper.elem) {
                return Err(format!(
                    "部材 {} のダンパー総重量が重複しています",
                    damper.elem.0
                ));
            }
            if !damper.total_weight.is_finite() || damper.total_weight < 0.0 {
                return Err(format!("部材 {} のダンパー総重量が不正です", damper.elem.0));
            }
            let elem = model.element(damper.elem).ok_or_else(|| {
                format!("ダンパー総重量の参照部材 {} がありません", damper.elem.0)
            })?;
            if !(elem.kind.is_weight_frame()
                || matches!(elem.kind, ElementKind::Brace | ElementKind::Damper))
                || elem.nodes.len() != 2
                || elem.nodes.iter().any(|id| {
                    model
                        .node(*id)
                        .is_none_or(|node| node.coord.iter().any(|v| !v.is_finite()))
                })
            {
                return Err(format!(
                    "部材 {} のダンパー総重量の対象・節点参照が不正です",
                    elem.id.0
                ));
            }
        }
        for elem in &model.elements {
            if elem.kind == ElementKind::Damper && !ids.contains(&elem.id) {
                return Err(format!("ダンパー部材 {} の総重量が未設定です", elem.id.0));
            }
        }
        Ok(())
    }

    /// 有効な鉄骨重量割増率（0 以下の入力は 1.0 とみなす）。
    pub fn effective_steel_factor(&self) -> f64 {
        if self.steel_weight_factor > 0.0 {
            self.steel_weight_factor
        } else {
            1.0
        }
    }
}

impl Model {
    pub fn load_case_referenced_by_combination(&self, id: LoadCaseId) -> bool {
        self.combinations
            .iter()
            .any(|c| c.terms.iter().any(|(lc, _)| *lc == id))
    }

    /// 材軸方向の部材荷重に使う i→j の単位ベクトル。節点不足・参照切れ・材長 1e-9 mm 未満は None。
    pub fn member_load_axis(&self, element: &ElementData) -> Option<[f64; 3]> {
        use crate::geom::vec3::{norm, sub, ZERO_TOL};
        let [i, j, ..] = element.nodes.as_slice() else {
            return None;
        };
        let d = sub(
            self.nodes.get(j.index())?.coord,
            self.nodes.get(i.index())?.coord,
        );
        let length_mm = norm(d);
        // 部材荷重の材軸は閾値ちょうどを含むため、閾値以下を除外する vec3::unit とは境界が異なる。
        if length_mm < ZERO_TOL {
            return None;
        }
        Some(d.map(|v| v / length_mm))
    }

    /// 部材別重量の参照先の実在を検査する。入力の完成度は検査しない。
    pub fn validate_member_weight_refs(&self) -> Result<(), crate::error::CoreError> {
        if let Some(cfg) = &self.load_cfg {
            cfg.validate_member_weight_refs(self)?;
        }
        self.weight_settings
            .validate(self)
            .map_err(crate::error::CoreError::InvalidInput)
    }

    /// 全荷重ケースの部材荷重方向を計算用に検証する。失敗はケース・荷重・部材を付けて返す。
    /// 荷重の強度・生成元・解析対象ケースの選択によらず検査し、入力は変更しない。
    pub fn validate_member_load_directions(&self) -> Result<(), String> {
        for case in &self.load_cases {
            for (index, load) in case.member.iter().enumerate() {
                load.validate_direction().map_err(|reason| {
                    format!(
                        "荷重ケース {} ({}) member[{}] ({}) 部材 {}: {}",
                        case.id.0, case.name, index, load.name, load.elem.0, reason
                    )
                })?;
            }
        }
        Ok(())
    }

    /// 部材荷重の位置・作用区分を検証する。不整合は荷重ケース・部材荷重添字・対象部材を付けて返す。
    pub fn validate_member_load_extents(&self) -> Result<(), String> {
        for case in &self.load_cases {
            for (index, load) in case.member.iter().enumerate() {
                let length_mm = self
                    .element(load.elem)
                    .map_or(0.0, |e| self.member_length(e));
                if matches!(load.extent, MemberLoadExtent::Following { .. })
                    && self.resolved_load_kind(load.elem, &load.extent, &load.kind)? != load.kind
                {
                    return Err(format!(
                        "{} 部材 #{} 荷重位置が参照先と一致しません",
                        case.name, load.elem.0
                    ));
                }
                load.validate_extent(length_mm).map_err(|reason| {
                    format!(
                        "荷重ケース {} ({}) member[{}] 部材 {}: {}",
                        case.id.0, case.name, index, load.elem.0, reason
                    )
                })?;
            }
        }
        Ok(())
    }
}

#[test]
fn append_scaled_loads_preserves_case_definition_order_and_load_sources() {
    let mut cases = default_load_cases().into_iter();
    let mut target = cases.next().unwrap();
    let original = NodalLoad::manual(NodeId(1), [1.0; 6]);
    target.nodal.push(original.clone());
    let mut source = cases.next().unwrap();
    source.nodal.push(NodalLoad::seismic_ai(
        StoryId(2),
        NodeId(4),
        [1.0, -2.0, 3.0, -4.0, 5.0, -6.0],
    ));
    let point = |p| {
        MemberLoad::auto(
            ElemId(1),
            [0.0, 1.0, 0.0],
            MemberLoadKind::Point { a: 800.0, p },
        )
    };
    let uniform = |w| MemberLoad::full_length_uniform(ElemId(2), [0.0, 0.0, -1.0], 1200.0, w);
    source.member = vec![point(10.0), uniform(-4.0)];

    target.append_scaled_loads(&source, -0.5);
    assert_eq!(target.name, DL_CASE_NAME);
    assert_eq!(target.kind, LoadCaseKind::Dead);
    assert_eq!(
        target.nodal,
        [
            original,
            NodalLoad::seismic_ai(StoryId(2), NodeId(4), [-0.5, 1.0, -1.5, 2.0, -2.5, 3.0],)
        ]
    );
    assert_eq!(target.member, [point(-5.0), uniform(2.0)]);
}

#[cfg(test)]
mod direction_tests {
    use super::*;

    #[test]
    fn direction_domain_is_independent_of_load_kind_intensity_and_source() {
        for kind in [
            MemberLoadKind::Point { a: 0.0, p: 0.0 },
            MemberLoadKind::Point { a: 0.0, p: 100.0 },
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1.0,
                w1: 0.0,
                w2: 0.0,
            },
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1.0,
                w1: 7.0,
                w2: -7.0,
            },
        ] {
            for source in [
                LoadSource::Manual,
                LoadSource::Auto,
                LoadSource::WallSelfWeight,
            ] {
                for (dir, valid) in [
                    ([0.0, 0.0, -1.0], true),
                    ([0.0, 3.0, -4.0], true),
                    ([1e-10, 0.0, -2.0], true),
                    ([1e-12, 0.0, 0.0], true),
                    ([f64::from_bits(1e-12_f64.to_bits() + 1), 0.0, 0.0], true),
                    ([f64::from_bits(1e-12_f64.to_bits() - 1), 0.0, 0.0], false),
                    ([0.0; 3], false),
                    ([1e-13, 0.0, 0.0], false),
                    ([1e-300, 0.0, 0.0], false),
                    ([1e300, 0.0, 0.0], false),
                    ([f64::NAN, 1.0, 0.0], false),
                    ([0.0, f64::INFINITY, 1.0], false),
                    ([1.0, 0.0, f64::NEG_INFINITY], false),
                ] {
                    let mut load = MemberLoad::manual(ElemId(0), dir, kind.clone());
                    load.source = source;
                    assert_eq!(load.validate_direction().is_ok(), valid, "{load:?}");
                }
            }
        }
    }

    #[test]
    fn model_direction_failure_identifies_case_member_index_name_and_element() {
        let mut model = Model::default();
        assert!(model.validate_member_load_directions().is_ok());
        let valid = MemberLoad::manual(
            ElemId(4),
            [0.0, 0.0, -2.0],
            MemberLoadKind::Point { a: 1.0, p: 0.0 },
        );
        let mut invalid = valid.clone();
        invalid.dir = [0.0; 3];
        invalid.name = "手入力P".into();
        model.load_cases = vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(8),
            name: "非選択ケース".into(),
            nodal: vec![],
            member: vec![valid, invalid],
            kind: LoadCaseKind::Other,
        }];
        let error = model.validate_member_load_directions().unwrap_err();
        for token in [
            "荷重ケース 8",
            "非選択ケース",
            "member[1]",
            "手入力P",
            "部材 4",
            "1e-12 未満",
        ] {
            assert!(error.contains(token), "{error}");
        }
    }
}

#[cfg(test)]
mod extent_tests {
    use super::*;

    #[test]
    fn issue635_fixed_distance_rejects_invalid_span_without_restricting_intensity_or_small_intervals(
    ) {
        let load = MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a: 0.0, p: 0.0 },
        );
        for length_mm in [f64::NAN, f64::INFINITY, -1.0, 0.0, 0.5e-9, 1e-9] {
            assert!(load.validate_extent(length_mm).is_err(), "L={length_mm} mm");
        }
        assert!(load.validate_extent(1.1e-9).is_ok());
        for (w1, w2) in [(0.0, 0.0), (1.0, -1.0)] {
            let load = MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 1e-10,
                    w1,
                    w2,
                },
            );
            assert!(load.validate_extent(6000.0).is_ok());
        }
    }

    #[test]
    fn missing_extent_keeps_fixed_distance_even_for_equal_intensity_full_span() {
        let load: MemberLoad = serde_json::from_value(serde_json::json!({
            "elem": 0, "dir": [0, 0, -1], "name": "", "source": "Manual",
            "kind": {"Distributed": {"a": 0, "b": 6000, "w1": 10, "w2": 10}}
        }))
        .unwrap();
        assert_eq!(load.extent, MemberLoadExtent::FixedDistance);
    }

    #[test]
    fn full_length_intent_rejects_inconsistent_distribution_and_generated_source() {
        let mut load = MemberLoad::full_length_uniform(ElemId(0), [0.0, 0.0, -1.0], 6000.0, 10.0);
        assert!(load.validate_extent(6000.0).is_ok());
        assert!(load.validate_extent(8000.0).is_err());
        assert!(load.validate_extent(0.0).is_err());
        load.source = LoadSource::Auto;
        assert!(load.validate_extent(6000.0).is_err());
        load.source = LoadSource::Manual;
        load.kind = MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 10.0,
            w2: 11.0,
        };
        assert!(load.validate_extent(6000.0).is_err());
        load.kind = MemberLoadKind::Point { a: 1000.0, p: 10.0 };
        assert!(load.validate_extent(6000.0).is_err());
    }
}
