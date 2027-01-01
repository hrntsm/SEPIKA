# ブレースの内力回復

[部材荷重（等価節点力・固定端内力）](../03_部材荷重.md)の項目一覧

合力と作用位置の 1 次モーメントがともに保存されるため、建物の総重量・支点反力はこの扱いに
よって変わりません。材軸方向の成分は形状関数が線形で静定分配と一致するので、配り方を
変える必要がありません。

内力回復でも、ブレースには軸力以外の固定端内力を与えません
（材軸直交成分は荷重ベクトル側で両端へ流し切っているためです）。

<div class="impl-ref">

**実装参照**　部材座標系の等価節点力と固定端内力は `sepika_element::frame::member_load`（`crates/sepika-element/src/frame/member_load.rs`）の `consistent_load_local`・`fixed_internal_local`、接続節点・仕口パネルの自由度への換算は `equivalent_nodal_load`（`crates/sepika-solver/src/common/assemble.rs`）です。

</div>
