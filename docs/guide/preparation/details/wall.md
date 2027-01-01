# RC壁の終局せん断耐力の計算条件

[準備計算（解析前の確認）](../index.md)の項目一覧

RC壁の終局せん断耐力の算定には、荒川minと荒川meanの2方式があります。**SEPIKAの既定は荒川mean**です。

- 物件ごとに一つの方式を保存し、建物全体の対象壁に適用します。
- 現行の Windows 版・Web 版の入力画面には、この方式を切り替える項目はありません。
- 共通の計算機能で方式を変更した場合は、影響を受ける解析と検定を再実行します。

採用式、適用範囲と結果の失効は[壁脚内力と初期耐力](../../../design/ultimate/08_03_RC壁の終局せん断耐力_荒川min_mean.md#終局せん断耐力の方式と入力)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/model/stress_cfg.rs`、`crates/sepika-design-jp/src/rc/wall_nonlinear.rs`、`crates/sepika-app/src/app/actions/pushover.rs`。

</div>
