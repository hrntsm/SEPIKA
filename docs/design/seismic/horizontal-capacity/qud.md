# Qud の入力と適用範囲

[保有水平耐力の判定](../01_保有水平耐力の判定.md)の項目一覧

## 法令の要求

令88条3項の必要保有水平耐力用地震力の C0 下限は1.0です。各係数の出典・版・条項・適用条件は[地震力の出典](../../../theory/loads/seismic-force/sources.md)を参照してください。

## SEPIKAの算定・適用条件

C0は1.0を採用します。周期は解析条件で選択した略算式を用い、参考固有値の存在によって周期を変更しません。地域係数・地盤種別は解析条件から採用し、地域根拠と地盤の適用は設計者が確認してください。

精算周期、PH 指定震度、指定 Ci の副剛床を含む Qud は、必要な適用条件が未検証なので理由付きで未対応とします。指定 Ci の副剛床重量を除いた主系統のせん断力だけで、層全体の必要耐力が満たされるとは判定しません。固有値解析と参考周期の取得は利用できます。

<div class="impl-ref">

**実装参照**：`App::compute_holding_capacity`（`crates/sepika-app/src/app/actions/design/holding.rs`）が `design_seismic_period` と `seismic_distribution_for_model` を用いて Qud を算定します。

</div>
