# 解析・質点系・時刻歴

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0373](../0373-common-initial-equilibrium.md) | 増分解析と立体の非線形時刻歴の長期架構用組合せと初期釣合い | — |
| [0372](../0372-first-yield-story-ductility.md) | 上下大梁・柱脚の初降伏基準による立体と質点系の比較 | — |
| [0371](../0371-trilinear-identification.md) | 層骨格の同定上限点・面積の保存と競合候補の警告付き採用 | — |
| [0370](../0370-common-nonlinear-strength.md) | 増分・時刻歴の材料強度を統一し、矩形RC柱・梁のせん断と屋上二軸仕口パネルを共用 | — |
| [0369](../0369-rc-beam-time-history-strength.md) | 矩形RC梁の時刻歴の主筋強度を保有水平耐力計算と統一 | [0370](../0370-common-nonlinear-strength.md) |
| [0342](../0342-story-plan.md) | 階高の一括変更、補助レベル、剛床の所属・専用代表・重量の再集計 | — |
| [0341](../0341-column-base.md) | 標準柱脚の適用、露出柱脚の回転ばねと下端剛域 | — |
| [0340](../0340-foundation-support.md) | 支点符号、基礎の支持位置、剛床と剛体接続、偏心と反力 | — |
| [0328](../0328-pushover-rc-shear.md) | 増分解析のRC壁・柱の引張軸力とスラブ付き梁本体の強軸せん断 | [0370](../0370-common-nonlinear-strength.md) |
| [0329](../0329-verified-capacity.md) | 非崩壊階の確認耐力、通し筋と未入力の接合詳細 | — |
| [0316](../0316-takeda-origin-reversals.md) | 武田型の再載荷先と内側の除荷剛性、原点指向型の正負別割線 | — |
| [0315](../0315-extended-masing.md) | 標準型の内側ループを閉じた後に再開する履歴枝 | — |
| [0314](../0314-newmark-method.md) | 立体架構と質点系で共通に選ぶ積分法と減衰力の切替診断 | — |
| [0306](../0306-shared-stiffness-damping.md) | 立体架構と質点系の剛性比例減衰の共用範囲 | — |
| [0305](../0305-peak-reversal-slope.md) | 最大点指向型で降伏後の目標を第2勾配で判定する条件 | — |
| [0304](../0304-post-yield-peak.md) | 最大点指向型の降伏後の目標候補 | [0305](../0305-peak-reversal-slope.md) |
| [0303](../0303-peak-reversal-after-cracking.md) | 最大点指向型の降伏前の反転と目標点 | — |
| [0297](../0297-member-defaults-axial-brace.md) | 部材用途別の非線形解析方式と鋼ブレースの軸ばね・最大圧縮時の端部伝達力 | — |
| [0296](../0296-rc-column-yield-rotation.md) | 矩形RC柱の材端集中ばねで用いる限界時の曲げ部材角 | — |
| [0295](../0295-rc-column-section-springs.md) | 増分解析における矩形RC柱の実配筋による軸力・二方向曲げの限界面と壁側柱の解放 | — |
| [0290](../0290-common-frame-response.md) | 柱梁の弾性部、増分・時刻歴の材端集中ばねとせん断ばねの共用 | [0369](../0369-rc-beam-time-history-strength.md) |
| [0289](../0289-rc-attached-fibers.md) | 矩形RC柱梁と一体の雑壁の端部ファイバー、圧縮限界と危険断面 | — |
| [0288](../0288-fiber-zero-hardening.md) | 増分・時刻歴での鉄骨・主筋・壁筋のファイバーの既定硬化率 | — |
| [0265](../0265-member-end-sections.md) | 柱・大梁の端部断面と中央断面の適用範囲 | — |
| [0263](../0263-directional-rigid-zones.md) | 梁要素の方向別剛域、基礎梁・壁との接合条件 | — |
| [0191](../0191-pushover-load-increments-only.md) | 増分解析はAi分布に基づく荷重増分に限る | — |
| [0190](../0190-remove-linear-timehistory-restart.md) | 立体線形時刻歴の途中保存・再開を廃止し、全区間の完了結果を保存する | — |
| [0188](../0188-planar-lumped-mass-single-diaphragm.md) | 二次元質点系の自動生成は各階一剛床とし、線形せん断型は層 Q/δ を用いる | — |
| [0180](../0180-remove-time-history-section-checks.md) | 時刻歴の断面検定の廃止。途中状態の継続利用は後続へ | [0190](../0190-remove-linear-timehistory-restart.md) |
| [0179](../0179-single-member-nonlinear-analysis-setting.md) | 部材別の方式の明示指定とマルチスプリング指定の廃止 | [0297](../0297-member-defaults-axial-brace.md) |
| [0177](../0177-remove-shell-elements.md) | シェル要素による解析を廃止する | — |
| [0108](../0108-eccentric-brace-buckling-length.md) | 偏心ブレースの接続と座屈長さの分離。直接指定の要件は後続へ | [0114](../0114-steel-buckling-length-defaults.md) |
| [0104](../0104-remove-axial-geometric-stiffness.md) | 軸力による幾何剛性を削除し、材料非線形と軸力を維持する | — |
| [0098](../0098-fixed-elastic-story-yield.md) | 初期剛性の固定、せん断成分の分離、未同定診断と入力識別 | [0371](../0371-trilinear-identification.md) |
| [0086](../0086-initial-stiffness-damping.md) | 非線形時刻歴の初期剛性比例減衰。幾何剛性の転送を除く | [0104](../0104-remove-axial-geometric-stiffness.md) |
| [0079](../0079-bending-shear-stick.md) | 曲げせん断型を弾性曲げと履歴せん断の直列要素で扱う | — |
| [0078](../0078-equilibrated-cholesky-condition-estimate.md) | 平衡化後の推定逆条件数で正定値求解の数値条件を診断する | — |
| [0067](../0067-nonlinear-timehistory-unconverged-rollback.md) | 骨組の非線形時刻歴の全体未収束は時刻開始状態へ復元して停止する | — |
| [0064](../0064-fiber-ms-axial-biaxial-consistency.md) | ファイバーの材料評価。マルチスプリングを除く | [0179](../0179-single-member-nonlinear-analysis-setting.md) |
| [0025](../0025-consistent-mass-section-properties.md) | 梁要素の整合質量と断面質量特性。マルチスプリングと SRC・CFT を除く | [0179](../0179-single-member-nonlinear-analysis-setting.md)、[0183](../0183-remove-src-cft.md) |
| [0023](../0023-hinge-detail-single-source-analysis-models.md) | ヒンジ詳細と解析要素のモデル共有。マルチスプリングを除く | [0179](../0179-single-member-nonlinear-analysis-setting.md) |
