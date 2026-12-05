# S柱梁接合部の設計用モーメント

[S柱梁接合部の仕口パネル検定](../07_01_S柱梁接合部の仕口パネル検定.md)の項目一覧

需要は同一状態の符号を保って柱の強軸・弱軸へ集約し、集約後の絶対値を各方向の降伏耐力と比較します。梁方向ごとの仮想の仕口パネルや、近い主軸への振分けは用いません。複数構面が同じ主軸へ寄与する場合は加算・相殺を含めて合成します。

### 解析のパネルせん断モーメントがある場合

解析で出力する \\( \boldsymbol{MS}=(M\_{SX},M\_{SY})^{\mathsf T} \\) を、採用柱の強軸・弱軸の需要 \\( \boldsymbol m=(m\_s,m\_w)^{\mathsf T} \\) へ戻します。[柱主軸と全体座標の変換](../../../theory/elements/06_パネルゾーン.md)の \\( \boldsymbol A=\boldsymbol B^{\mathsf T}\boldsymbol E \\) を用います。\\( \boldsymbol B \\) の列は柱主軸のモーメント方向の単位ベクトル、\\( \boldsymbol E \\) は全体X・Y成分を3次元へ埋め込む行列です。

\\[ \boldsymbol{MS}=\boldsymbol A^{\mathsf T}\boldsymbol m,\qquad \boldsymbol m=\boldsymbol A^{-\mathsf T}\boldsymbol{MS},\qquad {}\_pM\_s=m\_s,\quad {}\_pM\_w=m\_w \\]

有限で非退化の逆変換が必要です。傾斜柱の \\( \boldsymbol A \\) は直交行列として扱いません。梁高さによる需要の倍率補正は行いません。

解析は接続梁の \\( d\_b \\) の**共通最大値を両主軸に使用**します。検定耐力は各主軸に参加する梁構面の上下フランジ位置から定めた \\( d\_b \\) と、方向別の抵抗板を使います。両者の \\( d\_b \\) が異なる方向は、解析需要と耐力の実幾何との対応が未確認のため未算定です。高さの一致判定の数値公差は \\( 2\times10^{-6} \\) mmです。

### 解析のパネルせん断モーメントがない鉛直柱

同一状態の梁端内部モーメントと柱端内部力を全体座標へ変換し、鉛直柱の主軸へ集約します。以下では評価主軸のモーメント方向を単位ベクトル \\( \boldsymbol b\_a \\)（\\( a=s,w \\)）、鉛直上向きを \\( \boldsymbol z \\)、構面内の水平正方向を \\( \boldsymbol h\_a=\boldsymbol b\_a\times\boldsymbol z \\) とします。モーメント正は各軸の右ねじ方向です。

| 記号 | 意味 | 単位・符号 |
| --- | --- | --- |
| \\( \boldsymbol l\_{e,k} \\) | 部材 \\( e \\) の局所 \\( k=x,y,z \\) 軸の全体座標単位ベクトル | 無次元、局所xはi→j |
| \\( \boldsymbol M\_e^{\mathrm{int}},\boldsymbol F\_e^{\mathrm{int}} \\) | 接合部側の材端内部モーメント・力を全体座標に変換したベクトル | N·mm、N |
| \\( \eta\_e \\) | 内部材端力から節点抵抗 \\( Ku \\) への端符号 | i端は−1、j端は+1 |
| \\( \boldsymbol n\_\pi \\) | 梁構面 \\( \pi \\) の水平な曲げ回転軸 | 無次元、水平構面内軸 \\( (u\_x,u\_y,0) \\) に対して \\( (-u\_y,u\_x,0) \\) |
| \\( s\_c \\) | 柱のi→j材軸の鉛直成分の符号 | 上向き+1、下向き−1 |
| \\( B\_a,C\_a \\) | 梁端の主軸合成、柱端力の腕長補正 | N·mm、符号付き |

局所端力の成分を \\( M\_{e,k}^{\mathrm{int}},F\_{e,k}^{\mathrm{int}} \\) とすると、全体座標への変換と節点抵抗への換算は次式です。モーメントもせん断力も、数値の絶対値へ置き換えません。

\\[ \boldsymbol M\_e^{\mathrm{int}}=\sum\_{k=x,y,z} M\_{e,k}^{\mathrm{int}}\boldsymbol l\_{e,k},\qquad \boldsymbol F\_e^{\mathrm{int}}=\sum\_{k=x,y,z} F\_{e,k}^{\mathrm{int}}\boldsymbol l\_{e,k} \\]

\\[ \boldsymbol M\_e^{Ku}=\eta\_e\boldsymbol M\_e^{\mathrm{int}},\qquad \boldsymbol F\_e^{Ku}=\eta\_e\boldsymbol F\_e^{\mathrm{int}},\qquad \eta\_i=-1,\quad\eta\_j=+1 \\]

梁はまず各構面の面内曲げを取り出し、それから柱主軸へ射影します。\\( \mathcal P\_a \\) はその主軸に参加する梁構面です。

\\[ B\_a=\sum\_{\pi\in\mathcal P\_a}\sum\_{e\in\pi}\eta\_e\bigl(\boldsymbol M\_e^{\mathrm{int}}\cdot\boldsymbol n\_\pi\bigr)\bigl(\boldsymbol n\_\pi\cdot\boldsymbol b\_a\bigr) \\]

柱は上下の接続柱を各1回数えます。柱軸方向の力は \\( \boldsymbol h\_a \\) との内積に寄与しません。方向別の \\( d\_b \\) を腕長に用い、柱端力補正と需要を次式で求めます。

\\[ C\_a=-\frac{d\_b}{2}\sum\_c s\_c\bigl(\boldsymbol F\_c^{\mathrm{int}}\cdot\boldsymbol h\_a\bigr),\qquad {}\_pM\_a=B\_a-C\_a=B\_a+\frac{d\_b}{2}\sum\_c s\_c\bigl(\boldsymbol F\_c^{\mathrm{int}}\cdot\boldsymbol h\_a\bigr) \\]

下図は整列した単一構面について、需要組立に用いる梁端偶力と上下柱端せん断力を取り出した自由体図です。矢印は**節点抵抗 \\( Ku \\) 側**の正方向です。\\( \boldsymbol b\_a \\) は紙面奥向き（⊗）、その正のモーメントは時計回り（↻）です。柱端せん断力を上側で \\( +Q\_U\boldsymbol h\_a \\)、下側で \\( -Q\_L\boldsymbol h\_a \\) と定義します。梁端の \\( B\_L,B\_R \\) も \\( Ku \\) に換算した構面内曲げです。

```text
                          z ↑
                 上柱   QU →       ── 上フランジ中心
                         │    ↑
                         │    │ db/2
              BL ↻       │    ↓       ↻ BR
左梁 ──────────────────── O ──────────────────── 右梁    ha →
                         │    ↑          ba = ⊗（紙面奥）
                         │    │ db/2
                 下柱   ← QL  ↓    ── 下フランジ中心

    梁端偶力の合成 B = BL + BR
    柱端せん断の偶力 C = (QU + QL) db/2（時計回り正）
    仕口パネル需要 pM = B − C
```

柱材軸が上下どちら向きでも、接合部が部材のi端なら \\( \eta=-1 \\)、j端なら \\( \eta=+1 \\) となることから、上・下柱のこの定義は次式に一致します。

\\[ Q\_U=-s\_U\bigl(\boldsymbol F\_U^{\mathrm{int}}\cdot\boldsymbol h\_a\bigr),\qquad Q\_L=-s\_L\bigl(\boldsymbol F\_L^{\mathrm{int}}\cdot\boldsymbol h\_a\bigr) \\]

\\[ {}\_pM=B\_L+B\_R-(Q\_U+Q\_L)\frac{d\_b}{2} \\]

この図の \\( d\_b/2 \\) は標準形式の補正腕長であり、共通の鉛直偏心を新しいパネル中心へ置き換えるものではありません。一般の回転した柱断面・複数構面では上のベクトル式を用います。柱補正を梁構面ごとに繰り返さず、主軸へ合成した梁需要に1回だけ適用します。上柱・下柱・左右梁のいずれかが存在しない場合は、その存在しない部材の項を含めません。存在する部材の応力未取得を0とはしません。

**解析のパネルせん断モーメントを持たない非鉛直柱の材端力組立は未対応であり、理由付き未算定とします。** 鉛直柱用の高さ方向・腕長を傾斜柱へそのまま適用した結果を、適合や安全側の評価に用いません。柱断面だけが梁方向に対して回転した鉛直柱は、この制限の対象ではありません。

**検定の実施可否はパネルのモデル化・設計用モーメントの取得の有無に依らず、最初に幾何の適用条件で判定します。** 梁・柱応力が未取得の場合も、0で補って適合にしません。

**記号・単位**

| 記号 | 意味 | 単位 |
|------|------|------|
| \\( {}\_p M\_y \\) | 柱梁接合部の降伏耐力 | N·mm |
| \\( {}\_p M \\) | 柱梁接合部の設計用モーメント | N·mm |
| \\( V\_e \\) | 評価する柱主軸方向の抵抗板と、適用条件を満たすdbから求める実効体積 | mm³ |
| \\( \kappa \\) | 柱梁接合部の形状係数（H形／角形／円形） | - |
| \\( n \\) | 柱梁接合部の検定に用いる対象柱の軸力比 | - |
| \\( F\_y \\) | 柱梁接合部に用いる柱側鋼材の基準強度（F 値） | N/mm² |
| \\( d\_b \\) | 梁フランジ板厚中心間距離 | mm |
| \\( M\_{SX}, M\_{SY} \\) | 解析が出力する X・Y 方向の仕口パネル要素のせん断モーメント | N·mm |
| \\( B\_L, B\_R \\) | 左・右梁端の節点抵抗符号へ換算した構面内曲げモーメント | N·mm |
| \\( Q\_U, Q\_L \\) | 上・下柱のせん断力（自由体図の正方向） | N |

<div class="impl-ref">

**実装参照**：`sepika_design_jp::joint_wiring::steel_panel`、`crates/sepika-design-jp/src/joint_wiring/steel_panel.rs`、`sepika_design_jp::steel::panel_zone`、`crates/sepika-design-jp/src/steel/panel_zone.rs`。

</div>
