# 算定式（梁）

[鋼梁・柱の組合せ応力検定](../03_04_鋼梁_柱の組合せ応力検定.md)の項目一覧

軸力・曲げによる応力度:

\\[ \sigma\_{ax} = |N|/A,\quad \sigma\_{by} = |M\_z|/Z,\quad \sigma\_{bz} = |M\_y|/Z\_{\text{弱軸}} \\]

円形鋼管は強軸・弱軸の曲げモーメントを合成した \\( \sigma\_b \\) で代表させます:

\\[ \sigma\_b = \sqrt{M\_z^2 + M\_y^2}/Z \\]

軸力＋二軸曲げの組合せ検定。圧縮時（\\( f\_c \\) は座屈を考慮した許容圧縮応力度）:

\\[ \sigma\_c/f\_c + \sigma\_{by}/f\_b + \sigma\_{bz}/f\_t \le 1.0 \\]

（円形鋼管は \\( \sigma\_c/f\_c + \sigma\_b/f\_b \\)）。引張時:

\\[ (\sigma\_t + \sigma\_{by} + \sigma\_{bz})/f\_t \le 1.0 \\]

（円形鋼管は \\( (\sigma\_t + \sigma\_b)/f\_t \\)）。対称H形鋼梁の引張力と強軸曲げの位置には[式(6.3)・(6.4)](tension.md)を使います。その他の位置では単独曲げの検定 \\( \sigma\_{by}/f\_b \\)（円形鋼管は \\( \sigma\_b/f\_b \\)）・\\( \sigma\_{bz}/f\_t \\) も行います。

許容圧縮応力度 \\( f\_c \\) は、強軸・弱軸それぞれの座屈長さによる細長比のうち大きい方で算定します:

\\[ \lambda = \max(l\_{ky}/i\_y,\ l\_{kz}/i\_z),\quad i\_y = \sqrt{I\_y/A},\quad i\_z = \sqrt{I\_z/A} \\]

（\\( l\_{ky} \\): 強軸まわり座屈長さ、\\( l\_{kz} \\): 弱軸まわり座屈長さ。両者とも部材長のとき \\( \lambda = l\_k/i\_{\min} \\)、\\( i\_{\min} = \sqrt{\min(I\_y, I\_z)/A} \\) に一致します。）

通常S主架構部材の圧縮検定は、[軸別の直接入力または節点間距離による既定値](../03_06_鋼部材の座屈長さ_有効細長比.md#柱の座屈長さ係数-k)を用います。

<div class="impl-ref">

**実装参照**：`sepika_design_jp::member_design_check::run_member_design_checks`、`crates/sepika-design-jp/src/member_design_check.rs`。

</div>
