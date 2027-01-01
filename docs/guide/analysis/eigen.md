# 固有値解析の条件

Windows 版・Web 版の[計算実行](index.md)からは開始できません。

- 共通の計算機能では、質量モデルと求めるモード数を指定します。結果は次数ごとに周期とモード形を確認します。
- 「地震力条件」の「固有値（地震力未対応）」は固有値解析の実行ボタンではありません。選ぶと[標準 EX・EY](../preparation/02_地震力_Ai分布.md)は未算定になります。

質量とモードの算定は[固有値解析の理論](../../theory/analysis/03_固有値解析.md)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-app/src/app/actions/eigen.rs`、`crates/sepika-desktop/src/ui/review/conditions.rs`。

</div>
