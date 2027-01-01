# 壁柱・側柱・上下梁の分担

[壁エレメントモデル（耐震壁）](../05_壁エレメントモデル.md)の項目一覧

次の図はRC置換壁の概念図です。中央の仮想壁柱は壁板を表し、左右の側柱と上下梁は別の部材です。

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 700 340" role="img" aria-labelledby="wall-role-title wall-role-desc" style="max-width:700px;width:100%;background:#fff;color:#172b3a">
<title id="wall-role-title">RC置換壁の部材の役割</title>
<desc id="wall-role-desc">壁板の一部と一体の面内曲げ剛性を持つ上下の弾性梁、中央の仮想壁柱、左右の独立側柱。側柱の両端は壁面法線まわりの回転を解放し、軸と面外応答を保持する。</desc>
<rect x="170" y="75" width="310" height="190" fill="#e5f1f5" stroke="#9dbdc9"/>
<path d="M170 75H480 M170 265H480" stroke="#254d68" stroke-width="13"/>
<path d="M170 75V265 M480 75V265" stroke="#a85818" stroke-width="9"/>
<path d="M325 75V265" stroke="#347c91" stroke-width="12"/>
<g fill="white" stroke="#a85818" stroke-width="3"><circle cx="170" cy="75" r="9"/><circle cx="480" cy="75" r="9"/><circle cx="170" cy="265" r="9"/><circle cx="480" cy="265" r="9"/></g>
<g font-family="sans-serif" font-size="15" fill="#172b3a" text-anchor="middle"><text x="325" y="34">上下梁：壁板と一体の弾性梁</text><text x="325" y="55">面内曲げ剛性は仮想断面から算定</text><text x="325" y="304">○ 側柱両端の壁面法線まわり回転解放</text><text x="325" y="328">壁面内方向 →　　壁面法線 ⊙（紙面手前）</text><text x="85" y="151">独立側柱</text><text x="85" y="177">軸・面外を保持</text><text x="590" y="151">仮想壁柱</text><text x="590" y="177">壁板の置換部材</text></g>
<path d="M331 160H516 M120 164H163" stroke="#172b3a" stroke-width="1.5"/>
</svg>

壁の[面内有効せん断断面積](elastic.md#面内有効せん断断面積)には、既定で採用可能な側柱を算入します。壁板のみを選んだ場合も、独立側柱の壁面法線まわり回転を解放し、側柱自身の軸力・軸履歴と面外応答は保持します。

壁柱と側柱の軸抵抗を併せ持つ置換モデルであり、板と柱の重なり領域について実構造の応力分担を厳密に再現する保証ではありません。

壁単体、仮想壁柱、各独立側柱、上下梁を含む境界骨組の結果は、同じ力を重ねて加算しない範囲で読み取ってください。

<div class="impl-ref">

**実装参照**　`crates/sepika-element/src/wall/wall_element.rs`、`crates/sepika-core/src/model/wall_side_column.rs`。

</div>
