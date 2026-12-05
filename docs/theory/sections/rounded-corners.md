# フィレット・角Rの材料領域

H 形鋼は、ウェブと上下フランジの内隅 4 か所に接する円弧でフィレットを定義します。
角形鋼管 は、外形 H×B の角丸矩形と内形 (H−2t)×(B−2t) の角丸矩形の差を鋼管領域とします。
角Rを ro、内角Rを ri とすると、ri=max(ro−t,0) です。

ro=0 は内外とも直角、0<ro<t は内側が直角となるモデルです。
独立した内角Rの入力は持ちません。
これは入力形状の定義であり、実製品の角部を安全側へ置換したとの認定ではありません。

## 寸法図と隅部の面積

下図は寸法・材料領域の対応を示す模式図です。灰色は直角の板組または角丸鋼管、緑はH形に加えるフィレット、赤は外形矩形から除く隅部です。
H形の緑領域は内隅4か所で同じ形です。角形鋼管は一様厚さ \\(t\\) の場合を示します。

<svg viewBox="0 0 660 290" role="img" aria-label="H形のフィレットと角形鋼管の寸法図" style="width:100%;max-width:660px;background:white;color:black">
<g font-family="sans-serif" font-size="14" fill="black">
<text x="35" y="20">H形：フィレットを加算</text>
<path d="M40 40H220V60H140V210H220V230H40V210H120V60H40Z" fill="#cbd5e1" stroke="#334155"/>
<path d="M140 60H155A15 15 0 0 0 140 75ZM120 60H105A15 15 0 0 1 120 75ZM140 210H155A15 15 0 0 1 140 195ZM120 210H105A15 15 0 0 0 120 195Z" fill="#15803d"/>
<g stroke="#334155" fill="none">
<path d="M40 32H220M30 40V230M225 40V60M120 245H140M155 75V60M130 135H155V75"/>
<path d="M40 135H230M130 30V250" stroke-dasharray="4 4"/>
</g>
<circle cx="155" cy="75" r="2"/>
<text x="123" y="30">B</text><text x="12" y="140">H</text><text x="230" y="55">tf</text><text x="117" y="265">tw</text>
<text x="160" y="73">r</text><text x="160" y="107">cH</text><text x="138" y="151">cB</text><text x="160" y="92">円中心</text>
<text x="350" y="20">角形鋼管：外形 − 内形</text>
<rect x="355" y="40" width="170" height="190" rx="30" fill="#cbd5e1" stroke="#334155"/>
<rect x="365" y="50" width="150" height="170" rx="20" fill="white" stroke="#334155"/>
<path d="M495 40H525V70A30 30 0 0 0 495 40Z" fill="#fca5a5"/>
<g stroke="#334155" fill="none">
<path d="M355 32H525M345 40V230M440 135H495V70M495 70H525M495 70V50M395 40V50"/>
<path d="M355 135H535M440 35V240M495 40H525V70" stroke-dasharray="4 4"/>
</g>
<circle cx="495" cy="70" r="2"/>
<text x="430" y="30">B</text><text x="327" y="140">H</text><text x="399" y="63">t</text>
<text x="500" y="85">ro</text><text x="475" y="63">ri</text><text x="450" y="151">cB</text><text x="500" y="111">cH</text>
<text x="368" y="257">内形：幅 B−2t、高さ H−2t</text>
<text x="368" y="279">ro ≥ t のとき内外円弧は同心</text>
</g>
</svg>

\\(c\_H\\)、\\(c\_B\\) は全体図心から当該隅部の円中心までの、せい方向・幅方向の距離です。
角丸矩形の外形には \\(r=r\_o\\)、内形にはその幅・高さと \\(r=r\_i\\) をそれぞれ代入します。
内角Rが0の場合は、内形の隅部除去量も0です。

隅部1か所の共通計算には、次の局所領域 \\(S\\) を用います。
一辺 \\(r\\) の正方形から、円中心 \\(C\\) に中心を置く半径 \\(r\\) の四分円を除いた部分です。

<svg viewBox="0 0 390 195" role="img" aria-label="隅部領域Sと円中心からの局所座標uとv" style="width:100%;max-width:390px;background:white;color:black">
<g font-family="sans-serif" font-size="14" fill="black">
<path d="M45 25H165V145A120 120 0 0 0 45 25Z" fill="#fca5a5"/>
<path d="M45 25H165V145H45ZM45 25A120 120 0 0 1 165 145" fill="none" stroke="#334155"/>
<path d="M45 155V15M35 145H185" fill="none" stroke="#334155"/>
<circle cx="45" cy="145" r="3"/>
<text x="25" y="165">C</text><text x="185" y="150">u</text><text x="30" y="15">v</text>
<text x="95" y="178">r</text><text x="18" y="85">r</text><text x="145" y="48">S</text>
<text x="210" y="68">赤：正方形 − 四分円</text><text x="210" y="95">u, v：円中心からの距離</text>
</g>
</svg>

面積 \\(a\\) [mm²]、局所一次モーメント \\(m\\) [mm³]、局所二次モーメント \\(q\\) [mm⁴] は対称性より次式です。

\\[ a=\int\_S dA=(1-\pi/4)r^2 \\]

\\[ m=\int\_S u\\,dA=\int\_S v\\,dA=r^3/6 \\]

\\[ q=\int\_S u^2\\,dA=\int\_S v^2\\,dA=(1/3-\pi/16)r^4 \\]

## 質量・重量・剛性への適用

設計重量は断面表のA に、物理質量と質量二次モーメントは材料領域の A・Iy・Iz に各材料の密度を掛けます。
カタログ・直接入力の入力性能は形状算定値で上書きせず、入力性能だけで成立する計算は、角Rが未知でも継続します。
ただし、コアやファイバーなど未知寸法を必要とする計算は理由付きエラーとなります。

一般ブレースも、物理質量はこの共通の材料領域算定を用います。
軸剛性の A はカタログ・直接入力値を保護したまま保持し、質量源の A と混同しません。
集中質量・整合質量は同じ単位長さ質量を用い、形状がない場合は直接入力性能と主材料から算定します。

J は [H形](h-section.md#ねじり定数)・[角形鋼管](box-section.md#ねじり定数)それぞれのねじりモデルを用います。剛性用の鋼材せん断面積にはフィレット・角Rを反映していません。
検定用の角形鋼管せん断面積は別の定義で角Rを参照し、本節の材料領域の差分そのものを用いるものではありません。
鋼材せん断面積のこの扱いを安全側とは認定しておらず、剛性・検定の用途別採用根拠は[#951](https://github.com/hrntsm/SEPIKA/issues/951)で追跡します。

弾性梁・ファイバーの集中質量と整合質量は、同じ単位長さ質量を用います。
地震用重量と物理質量は採用目的が異なります。

階の動的質量と二次部材の物理質量相当自重も、共通の材料領域から求める単位長さ質量を用います。
解析要素の質量行列分は割増前の質量とし、補正質点は割増・付加重量を含む物理質量との差で求めます。
断面表のA は設計 DL・設計地震用重量の算定で保護し、物理質量から逆算して上書きしません。
必要な材料領域や質量特性が解決できない場合、自重・階質量の生成は理由付きエラーで中断し、質量ゼロに補完しません。
角Rが未知の角形鋼管で A だけが直接入力され、Iy・Iz が形状未算定の断面もこの対象です。
角Rが未知でも A・Iy・Iz がすべてカタログ・直接入力の角形鋼管では、物理質量と質量二次モーメントにそれらの値を用います。H形のフィレット半径が未指定の場合は、半径0の材料領域を用います。

<div class="impl-ref">

**実装参照**：材料領域は `SectionShape::{rounded_steel_properties, rounded_core_properties}`（`crates/sepika-core/src/section_shape/rounded.rs`）、質量特性は `SectionMassProperties::try_from_section`（`crates/sepika-core/src/model/mass.rs`）です。

</div>
