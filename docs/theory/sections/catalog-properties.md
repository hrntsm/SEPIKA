# 鋼材カタログ表値の扱い

<a id="鋼材カタログ表値の扱い-1"></a>

カタログ断面の諸元は表値をそのまま用い、再計算しません。
CSV は cm 系のため面積は 100 倍、断面二次モーメント・ねじり定数は 10⁴ 倍して mm 系へ換算します。

幅厚比判定用の寸法は断面名から復元し、フィレット半径・角Rは CSV の専用列から保持します。
表値からフィレット半径・角Rを逆算することはありません。
丸鋼管の幅は外径を用います。

<div class="impl-ref">

**実装参照**　`sepika_section::catalog::to_section`（`crates/sepika-section/src/catalog.rs`）が表値を用いた断面生成を行い、CSV の mm 系換算は同モジュールの `parse_csv`、断面名からの形状復元は `parse_shape_from_name` が担います。

</div>
