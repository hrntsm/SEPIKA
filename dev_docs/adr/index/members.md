# 階・部材配置・断面

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0350](../0350-elastic-member.md) | 材端の回転条件と弾性剛性倍率を元材に保持する理由 | — |
| [0349](../0349-material-plan.md) | 標準参照と断面の採用材料を分けて保存する理由 | — |
| [0337](../0337-post-wall-input.md) | 間柱の荷重伝達と柱としての解析、方立壁の層加算 | — |
| [0336](../0336-column-brace-checks.md) | 分割した柱・一般ブレースの元材単位の検定と軸別座屈長さ | — |
| [0335](../0335-brace-pairs.md) | ブレース一組の取付節点と交差節点の面内釣合い | [0336](../0336-column-brace-checks.md) |
| [0334](../0334-wall-segments.md) | 分割壁の支持辺・取付区間と壁偏心の線形解析 | — |
| [0333](../0333-wall-layout.md) | EW・W の設計意図、壁開口・完全スリットの入力 | [0334](../0334-wall-segments.md) |
| [0332](../0332-edge-slabs.md) | 張出し床板の支持辺、鉛直荷重の分配と内側床板の連続に関する警告 | — |
| [0186](../0186-unify-symmetric-h-section-shapes.md) | 上下対称H形断面を製法で分類しない | — |
| [0185](../0185-remove-attached-plates.md) | 張出し床板を除き、床板・壁版は割当領域へ割り当てる形式に限る | [0332](../0332-edge-slabs.md) |
| [0184](../0184-single-element-frame-members.md) | 線材部材は一つの等断面要素で表す | — |
| [0181](../0181-registered-section-use.md) | 柱・大梁と二次部材の用途は割当断面で決め、配置候補と計算上の支持を分ける | — |
| [0106](../0106-beam-end-offsets.md) | 部材端別 XYZ 偏心の明示と実配置・接続の分離。交換入力を除く | [0141](../0141-remove-st-bridge.md) |
| [0076](../0076-beam-eccentric-connection.md) | 実材軸への偏心接続。幾何剛性・未指定時の扱い・XYZ入力は後続へ | [0104](../0104-remove-axial-geometric-stiffness.md)、[0106](../0106-beam-end-offsets.md) |
| [0075](../0075-rc-beam-length-weighted-slab-thickness.md) | RC梁の床板厚を各側の取付長で加重平均する | — |
| [0072](../0072-slab-actual-placement.md) | 床板の実配置を支持座標から分離する | — |
| [0070](../0070-story-fl-sl.md) | 階の FL・SL と用途別の高さ。原階の同期と自立壁の n 倍法を除く | [0141](../0141-remove-st-bridge.md)、[0185](../0185-remove-attached-plates.md) |
| [0051](../0051-stbridge-strength-input-and-section-material.md) | 断面による材料割当。ST-Bridge の元強度指定と SRC 固有の参照を除く | [0141](../0141-remove-st-bridge.md)、[0183](../0183-remove-src-cft.md) |
| [0042](../0042-attached-slab-validation-and-support-resolution.md) | 編集候補の所有境界。取付き床板・MCP・交換入力の検査を除く | [0185](../0185-remove-attached-plates.md)、[0140](../0140-remove-mcp-and-local-ai.md)、[0141](../0141-remove-st-bridge.md) |
| [0039](../0039-section-property-basis.md) | 断面性能とねじり定数 J の算定元。H形の半径・ねじり定数と CFT は後続へ | [0186](../0186-unify-symmetric-h-section-shapes.md)、[0183](../0183-remove-src-cft.md) |
| [0034](../0034-rc-section-purpose-types-and-real-rebar.md) | RC 断面の用途と実配筋モデル。交換出力・SRC・数量積算を除く | [0141](../0141-remove-st-bridge.md)、[0183](../0183-remove-src-cft.md)、[0187](../0187-remove-quantity-takeoff.md) |
| [0020](../0020-assign-plates-to-member-bounded-regions.md) | 床板・壁版は支持部材で分割した領域へ割り当てる。取付き版と MCP の編集入口は廃止 | [0140](../0140-remove-mcp-and-local-ai.md)、[0185](../0185-remove-attached-plates.md) |
| [0004](../0004-story-and-diaphragm-separation.md) | 階と剛床を分離し、階は床レベル基準の利用者定義とする | — |
