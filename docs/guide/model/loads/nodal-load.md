# 節点荷重の入力と対象の選択

1. 「荷重」→「節点荷重」で、図上の節点にスナップするか、選択材の i 端・j 端を指定します。
2. ケースと対象を確認し、全体座標で力 Fx・Fy・Fz（kN）、モーメント Mx・My・Mz（kN·m）の順にカンマで区切って入力します。末尾に空白と荷重名を付けられます。
3. Enter で位置・向き・大きさを確認し、もう一度 Enter で確定します。Esc で取り消します。

例えば `2,0,-5,0,3,0 機器` は X 方向に 2 kN、下向きに 5 kN、Y 軸まわりに 3 kN·m です。**下向きの節点荷重は Fz が負**です。

[一括編集時の単位](index.md#荷重タブでの入力)と[節点荷重の加算](../../../theory/loads/07_荷重の入力.md#節点荷重)も確認してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/editing/loads.rs`、`crates/sepika-desktop/src/ui/batch.rs`。

</div>
