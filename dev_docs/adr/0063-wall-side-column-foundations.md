# 側柱の物理分類・回転接続・局所釣合いを要素表現から分離する

Status: partially superseded by ADR-0183（SRC置換壁）

2026年10月18日の[#496](https://github.com/hrntsm/SEPIKA/issues/496)で、[壁エレメント](0013-adopt-wall-element-model.md)の[側柱の断面算入](0019-material-wall-section-and-directional-strength.md)と解放判定が要素の表現で変わらないよう、次の三つを分けた。純鋼板の境界柱への適用は[純鋼板耐震壁の廃止](0148-steel-calculation-sources.md)で終了した。

- [物理分類](../../crates/sepika-core/src/model/wall_side_column.rs)は明示材料・断面用途・鉛直側縁・両端節点を基に全候補と理由を保持する。最初の一致だけを採ると重複や非平行な共有を見落とす。材料不明をRCと推定せず、分類と解析・耐力式の適用可否を分ける。
- [回転接続](../../crates/sepika-element/src/wall/side_column/release_connection.rs)は材料の断面軸を保ち、壁面法線の断面内射影に沿う回転だけを解放する。材料軸まで回すと構成則の意味が変わり、固定を大きなばねで近似すると条件数と応答がばね値に左右される。元の端部条件と直列に接続し、内力・残差・接線を同じ写像で仕事共役に変換する。
- [局所釣合い](../../crates/sepika-element/src/wall/side_column/local_equilibrium.rs)は同じ確定履歴から荷重を含む内部回転の残差を解き、収束した試行の内力と縮約接線を返す。非線形内力は縮約剛性と変位の積では復元できない。[線形求解](../../crates/sepika-math/src/dense_lu.rs)で正定値を仮定せず、特異・非有限・不収束・評価失敗を弾性化や正則化で成功に読み替えない。材料と内部回転の履歴は局所収束だけでは確定しない。

[解析別の適用条件](../../docs/theory/elements/05_壁エレメントモデル.md)には、単体試験と壁系の独立解析比較、実験による妥当性確認を区別して用いる。分離前の検証や基盤の採用だけでは#496の全7条件の達成を示せず、準静的な縮約だけでは動的解析・P–Δ・非平行共有柱への適用や、全状態での解の一意性と収束性を保証しない。
