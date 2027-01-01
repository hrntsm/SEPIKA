# 筋かいの種別

[部材の分類（FA〜FD・WA〜WD・BA〜BC）](../03_部材ランク.md)の項目一覧

## 告示の筋かいの種別

昭和55年建設省告示第1792号第3の筋かいの種別は、有効細長比 \\(\lambda\\) と基準強度 \\(F\\) [N/mm²] で区分します。

| 有効細長比 | 種別 |
|---|---|
| \\(\lambda\le 495/\sqrt{F}\\) | BA |
| \\(495/\sqrt{F}<\lambda\le 890/\sqrt{F}\\) | BB |
| \\(890/\sqrt{F}<\lambda<1980/\sqrt{F}\\) | BC |
| \\(\lambda\ge 1980/\sqrt{F}\\) | BB |

## SEPIKAがDsの自動判定で使う長さ

\\[
 i_{\min}=\sqrt{\frac{\min(I_y,I_z)}{A}},\qquad
 \lambda=\frac{L}{i_{\min}}
\\]

- \\(L\\) は判定対象の部材長 [mm] です。実材軸の両端を確定できるときはその距離を使い、実配置が未解決なら基準節点間の距離を使います。
- \\(A\\) は断面積 [mm²]、\\(I_y,I_z\\) は断面二次モーメント [mm⁴] です。部材長・断面積・小さい方の断面二次モーメントが0以下なら、この計算では種別を決めません。
- [圧縮耐力の計算に使う軸別の座屈長さ](../../allowable/03_06_鋼部材の座屈長さ_有効細長比.md)を直接指定しても、ここで使う \\(L\\) は変わりません。

筋かいの種別判定に用いるFも、通常鋼部材と同じ[材種・実板厚の選択規則](../../allowable/01_03_鋼材の許容応力度.md#鋼材のf値と入力条件)に従います。既知材種の表のFを保存された降伏応力で上書きせず、材料・必要厚・直接入力強度の不備を既定値で補いません。

例えば \\(F=235\\) N/mm² では、\\(\lambda=100\\) はBC、\\(\lambda=130\\) はBBです。種別を集計してDs表を読む例は、[S造の構造特性係数](../ds/steel.md)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-design-jp/src/secondary/holding_ds.rs`、`crates/sepika-design-jp/src/secondary/ds_group.rs`、`crates/sepika-core/src/model/axis.rs`。

</div>
