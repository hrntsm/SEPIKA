# 壁・接合部・剛性

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0312](../0312-rc-wall-zero-shear-span-contract.md) | RC壁のせん断スパン比0を有限な非負値として受理し、耐力式で1〜3に制限する。M=0・Q≠0の算定と壁全体の耐力としての設計採用を区別する | — |
| [0275](../0275-rc-wall-bars.md) | RC壁の縦横配筋の必須入力と実壁厚に対する鉄筋比の算定 | — |
| [0274](../0274-rc-attached-section.md) | 一体の袖壁・腰壁・垂れ壁付き断面の許容応力度、初降伏と検定面 | — |
| [0271](../0271-complete-slit-stiffness.md) | 完全スリットの接続先の初期剛性と端別の剛域 | — |
| [0268](../0268-rc-frame-wall-stiffness.md) | RC矩形柱・梁と一体の雑壁による剛性増大とせん断有効断面積の選択 | — |
| [0264](../0264-wall-shear-area.md) | 耐震壁の面内有効せん断断面積を建物共通で選択する | — |
| [0253](../0253-continuous-rc-wall-openings.md) | 開口を含む連続RC耐震壁の許容せん断力を一体算定する範囲 | — |
| [0234](../0234-continuous-rc-wall-allowable-shear.md) | スパン方向に連続するRC耐震壁の許容せん断力を一体算定する | — |
| [0212](../0212-rc-wall-overall-depth-and-fallback.md) | RC耐震壁の全せい・許容せん断力の代用範囲、短期安全性と両端曲げ降伏方式の保留 | — |
| [0203](../0203-rc-wall-opening-elastic-section.md) | RC耐震壁の線形軸・面内曲げ剛性には開口控除前のコンクリート総断面を使う | — |
| [0073](../0073-panel-connection-face-distance.md) | 仕口パネルの梁端接合面を既存入力から一意に解決する | — |
| [0069](../0069-panel-column-axes-and-h-weak-shear.md) | 仕口パネルの柱2主軸への接続。CFT 接合部の検定を除く | [0183](../0183-remove-src-cft.md) |
| [0068](../0068-panel-reference-column-lower-first.md) | 仕口パネルの参照柱を物理的な下側優先で統一する | — |
| [0065](../0065-elastic-wall-top-bottom-girders.md) | 壁上下の剛梁の扱い。マルチスプリングを除く | [0179](../0179-single-member-nonlinear-analysis-setting.md) |
| [0063](../0063-wall-side-column-foundations.md) | 側柱の分類・回転接続と局所釣合い。SRC 置換壁を除く | [0183](../0183-remove-src-cft.md) |
| [0055](../0055-rc-wall-static-face-and-initial-capacity.md) | RC壁の壁脚内力と初期耐力。横筋比・荒川式・標準 EX/EY の静的一次参照。Ds 算定の応力は後続へ | [0232](../0232-rc-wall-ds-shear-adopted-step.md) |
| [0045](../0045-wall-committed-response.md) | 壁単体の確定応答と GUI の照合。MCP の識別を除く | [0140](../0140-remove-mcp-and-local-ai.md) |
| [0024](../0024-separate-panel-element-and-joint-check.md) | 仕口パネル要素と接合部検定の分離。CFT を除く | [0183](../0183-remove-src-cft.md) |
| [0019](../0019-material-wall-section-and-directional-strength.md) | 壁の実断面と正負別せん断耐力のうち、SRC・CFT 固有の扱いを除く範囲 | [0183](../0183-remove-src-cft.md)、[0264](../0264-wall-shear-area.md) |
| [0013](../0013-adopt-wall-element-model.md) | 耐震壁は壁エレメント置換モデルを採用し、TVLEM は採用しない | — |
| [0006](../0006-wall-elements-generated-from-wall-plates.md) | 壁エレメントは壁版から都度生成する派生物とする | — |
