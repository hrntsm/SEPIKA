# 非線形解析方式の保存

[OVIKA — SEPIKA Project File](../01_プロジェクト形式_ovika.md)の項目一覧

入力モデルの `elements` では、柱・大梁を `kind: "Beam"` とし、`force_regime` に `"Fiber"`（ファイバー）または `"ConcentratedSpring"`（材端集中ばね）を指定します。既定値の `"Fiber"` が適用されるのは `force_regime` を省略した場合だけです。指定値が二択のどちらでもない場合は、読込を拒否します。

操作と適用条件は[非線形解析方式の指定](../../../../theory/nonlinear/nonlinear-beam/settings.md)を参照してください。
