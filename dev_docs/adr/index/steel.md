# 鋼構造・二次部材

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0367](../0367-steel-shear-energy.md) | 鋼線材の弾性・増分・時刻歴解析に共通のエネルギー等価せん断面積と警告条件 | — |
| [0357](../0357-steel-elastic-shear-area.md) | 上下対称H形断面・等厚の箱形断面と角形鋼管・中実丸鋼の方向別の指定と弾性解適用外の板面積・警告 | [0367](../0367-steel-shear-energy.md) |
| [0322](../0322-column-beam-floor-check.md) | ルート3のBCP・BCRの階別検定、方向別のルート指定と地震時軸力倍率 | — |
| [0321](../0321-cold-formed-column-beam-ratio.md) | 冷間成形角形鋼管柱の柱梁耐力比と床位置の参考比較。節点の参考比較を継続 | [0322](../0322-column-beam-floor-check.md) |
| [0327](../0327-roof-panel-yield-surface.md) | 屋上の二方向仕口パネルで下柱軸力全量と円形降伏面を使い、一軸・二軸の二次勾配をゼロにする | [0370](../0370-common-nonlinear-strength.md) |
| [0320](../0320-single-column-panel.md) | 片側柱の静的検定で解析したパネルせん断モーメントと実柱軸力を用い、下柱に代わる鉛直支点では反力と平均する | — |
| [0319](../0319-vertical-lower-column-panel.md) | 短期の材端力検定で鉛直化した下柱から接合部パネルの諸元・検定軸と梁の評価面を決め、上下柱の差を警告する | — |
| [0318](../0318-steel-shear-combination.md) | 対称H形鋼・角形鋼管・一般断面の柱と梁、正方形等厚の接合部パネルは二方向せん断をベクトル和で合成し、絶対値和も選択できる | — |
| [0317](../0317-inclined-square-tube-panel-check-axes.md) | 傾斜した正方形等厚鋼管柱の短期検定では、鉛直と仮定した接合部パネルの水平な直交2軸について設計用モーメントを求める | — |
| [0313](../0313-inclined-column-vertical-panel-assumption.md) | 傾斜柱の材端力経路は接合部パネルを鉛直と仮定し、梁フランジ中心間の鉛直dbと実境界断面力から設計用モーメントを算定する | [0319](../0319-vertical-lower-column-panel.md) |
| [0311](../0311-symmetric-h-column-full-tension.md) | 対称H形鋼柱の全断面引張は横座屈を考慮せず引張側の式で照査し、二軸曲げは準用。圧縮が残る二軸曲げの圧縮側は保留 | — |
| [0308](../0308-steel-shape-concrete-primary-material-scope.md) | 鋼断面形状に鉄筋・コンクリートの主材料を割り当てた線材を解析対象外とし、編集・保存・読込だけを許可する | — |
| [0300](../0300-steel-ds-groups.md) | S造のDs用柱種別の補正、柱の耐力割合と群Dの条件 | — |
| [0299](../0299-steel-member-rank-by-f.md) | Ds用の炭素鋼の幅厚比種別と一般表の適用範囲 | — |
| [0298](../0298-steel-width-thickness-warning.md) | 鋼梁・鋼柱の幅厚比照査の共通化と設計採用時の警告 | — |
| [0286](../0286-steel-fiber-hinges.md) | 鉄骨ファイバーの方向別塑性化と機構の参考分類、H形大梁の横補剛仮定と設計採用 | — |
| [0285](../0285-secondary-bolt-in-plane.md) | 鋼小梁は鉛直反力、間柱は軸力と強軸せん断の合力で高力ボルト群を検定 | — |
| [0284](../0284-joist-bolt-standard-surface.md) | 鋼小梁の摩擦面はボルト種類別に標準施工を仮定し、標準外は別途照査 | [0285](../0285-secondary-bolt-in-plane.md) |
| [0282](../0282-steel-frame-checks.md) | 通常鋼柱の自動座屈長さと角形鋼管のせん断・鋼梁の横座屈・丸め残差 | — |
| [0239](../0239-required-steel-joist-bolts.md) | 鋼小梁支持端の高力ボルトは断面符号別に共有し、本数を明示する | [0284](../0284-joist-bolt-standard-surface.md) |
| [0230](../0230-steel-joist-web-shear.md) | 鋼小梁の長期ウェブせん断を総合判定に含める（両端と中央の3断面） | — |
| [0229](../0229-steel-panel-face-forces.md) | S仕口パネルの短期検定はパネル要素をモデル化しない場合にフェース応力を使う | [0319](../0319-vertical-lower-column-panel.md) |
| [0228](../0228-steel-concentrated-spring-plastic-moment.md) | 鋼材端集中ばねの全塑性モーメントと軸力・曲げの連成。せん断・横座屈・幅厚比 | [0286](../0286-steel-fiber-hinges.md)、[0297](../0297-member-defaults-axial-brace.md)、[0298](../0298-steel-width-thickness-warning.md) |
| [0226](../0226-standard-steel-shear-modulus.md) | 標準鋼材は学会規準表のせん断弾性係数を使う | — |
| [0225](../0225-steel-compression-formula-selection.md) | 鋼材の許容圧縮応力度は登録 E を使う学会規準式が既定。告示式も選択可 | — |
| [0224](../0224-steel-design-strength-list.md) | 鋼材の設計用基準強度は対応リストから決める | — |
| [0223](../0223-steel-route2-brace-stress-transfer.md) | S造ルート2の割増し応力は付録①を標準とし、柱軸力の下階伝達を照査する | — |
| [0211](../0211-derive-girder-bracing-positions-from-secondary-beams.md) | 鋼大梁の横補剛の候補位置を小梁の取付きから求める | — |
| [0210](../0210-steel-beam-code-lateral-buckling-factor.md) | 鋼梁の横座屈修正係数は補剛区間ごとに規準式で算定する | [0282](../0282-steel-frame-checks.md) |
| [0196](../0196-steel-column-lateral-buckling-default-c.md) | H形鋼柱の横座屈修正係数が求まらない場合は C=1.0 で算定する | — |
| [0148](../0148-steel-calculation-sources.md) | S造の算定根拠と座屈長さの既定値・RC増分解析のせん断到達点。SRC・CFT 固有の算定と 0357・0367 の初期せん断剛性用 As を除く | [0183](../0183-remove-src-cft.md)、[0357](../0357-steel-elastic-shear-area.md)、[0367](../0367-steel-shear-energy.md) |
| [0115](../0115-h-column-weak-axis-combined-stress.md) | 実寸不明のH形鋼柱では弱軸せん断と軸曲げの組合せを未算定とする | [0318](../0318-steel-shear-combination.md) |
| [0114](../0114-steel-buckling-length-defaults.md) | S部材の直接指定優先と梁・ブレースの既定値。時刻歴の断面検定を除く | [0180](../0180-remove-time-history-section-checks.md)、[0282](../0282-steel-frame-checks.md) |
| [0112](../0112-flat-bar-shear-unresolved.md) | 平鋼の柱・大梁のせん断に検定不能を適用する | — |
| [0102](../0102-secondary-beam-invalid-input.md) | 小梁の必要入力が不正な場合は検定全体をエラーにする | — |
| [0097](../0097-secondary-steel-post-check.md) | 間柱検定と鉛直荷重伝達の分離。フィレット半径と検定位置は後続へ | [0186](../0186-unify-symmetric-h-section-shapes.md)、[0182](../0182-normal-design-check-sections.md) |
| [0060](../0060-steel-directional-shear-ratio-sum.md) | 方向別の面積と軸の対応を維持し、垂直応力度の重複算入を避ける | [0318](../0318-steel-shear-combination.md) |
