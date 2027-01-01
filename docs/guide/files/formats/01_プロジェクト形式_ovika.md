# OVIKA — SEPIKA Project File

OVI（卵）とIKAを組み合わせた名前です。

SEPIKAの構造モデル、解析条件、解析結果などを、一つの卵のようにまとめて保存します。

OVIKA（`.ovika`）は SEPIKA ネイティブの保存形式です。入力モデルを格納し、保存・読込で入力を保持します。自動生成荷重と計算成果の同梱条件は[保存対象と再読込](project/saved.md)を参照してください。

<div class="impl-ref">

**実装参照**　`sepika_io::ovika::{save_ovika, load_ovika}`（`crates/sepika-io/src/ovika.rs`）が保存・読込します。

</div>

## 項目一覧

- [物件を開く・保存する](project/gui.md)
- [保存対象と再読込](project/saved.md)
- [外部波形と可搬性](project/waveforms.md)
- [保存形式の構成](project/archive.md)
- [形状・用途の保存条件](project/geometry.md)
- [非線形解析方式の保存](project/nonlinear.md)
- [RC大梁の長期せん断ひび割れ許容指定の保存](project/cracking.md)
- [廃止されたモデル入力](project/retired.md)
- [未完成の入力と参照の整合性](project/incomplete.md)
- [保存結果の計算契約と再実行](project/results.md)
- [読込時の整合確認と保存方法](project/integrity.md)
- [梁の偏心の保存](project/eccentricity.md)
- [鉄骨部材の検定属性の保存](project/steel-check.md)
- [RC壁の配筋の保存](project/wall-rebar.md)
