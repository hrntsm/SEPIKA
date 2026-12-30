# 耐震指標・増分解析・保有水平耐力

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0365](../0365-maximum-ds-wall-shear.md) | 明示指定した最大DsによるRC柱・耐力壁のせん断力割増し省略 | — |
| [0364](../0364-rc-wall-failure-prevention.md) | RC耐力壁のせん断破壊と曲げ圧縮破壊の自動照査、個別確認を残す条件 | — |
| [0363](../0363-wall-side-column-interaction.md) | 耐震壁の面内と側柱の面外の照査、同時作用の取扱い | — |
| [0361](../0361-holding-adoption.md) | 保有水平耐力の採用条件。崩壊形、確認耐力、部材種別、RC柱の保証設計と二軸照査。引張履歴、側柱の同時作用、RC耐力壁の破壊防止に関する一律の制限を除く | [0362](../0362-rc-column-tension-review.md)、[0363](../0363-wall-side-column-interaction.md)、[0364](../0364-rc-wall-failure-prevention.md) |
| [0354](../0354-noncollapsed-steel-assumptions.md) | 非崩壊S造階の未指定条件の仮定と警告、設計用Dsの採用 | — |
| [0353](../0353-steel-story-ds-range.md) | 非崩壊S造階の柱梁群・筋かい群とDsの成立範囲、初回値と選定値の区別 | — |
| [0352](../0352-separate-story-ds.md) | 下階のRC壁のせん断終局点を延ばす試算と元架構の評価の分離 | — |
| [0326](../0326-directional-eccentricity.md) | 並進解析の方向別剛性が求まる場合は設計用Reを算定し、方向間連成の影響を警告する | — |
| [0292](../0292-pushover-gravity-bending.md) | 保有水平耐力の算定で柱・梁の長期曲げ省略を全材料で一括指定する | — |
| [0291](../0291-rc-beam-hinge-sign.md) | 材端別基準以外の略算判定と引張側の符号 | [0293](../0293-rc-beam-directional-springs.md) |
| [0287](../0287-pushover-target-and-stiffness.md) | 変形目標直下の再計算と任意の層の増分剛性比による停止 | — |
| [0277](../0277-rc-opening-piers.md) | 開口間の方立て壁を自動認識し、加算条件を層別に指定する | — |
| [0270](../0270-story-indicator-options.md) | 直交架構の偏心率・剛性率で加算雑壁を比較し、解析方法・重心・変位を独立に指定する | [0277](../0277-rc-opening-piers.md) |
| [0269](../0269-orthogonal-frame-eccentricity.md) | 直交架構の設計用偏心率は、鉛直変位の共有による直交方向力を解析に残して加力方向ごとに集計する | [0270](../0270-story-indicator-options.md)、[0326](../0326-directional-eccentricity.md) |
| [0244](../0244-pushover-qu-evaluation.md) | 増分解析でQuを評価する時点を終了目標と抵抗限界の先後で決める。目標をまたぐ場合の処理を除く | [0287](../0287-pushover-target-and-stiffness.md) |
| [0243](../0243-rc-brittle-member-shear-qu.md) | 事前指定したRC梁・柱のせん断破壊時に対象階のQuを求める | — |
| [0242](../0242-exclude-elastic-wall-girders-from-ds.md) | 壁と一体のRC剛梁をDsの自動部材種別と柱梁群の集計から除く | — |
| [0241](../0241-rc-noncollapsed-story-design-ds.md) | RC造の非崩壊階では最初の崩壊時点の応力から求めたDsを設計に用いる | — |
| [0236](../0236-rc-beam-end-yield-evidence.md) | RC梁の引張降伏先行はヒンジ表示と梁端断面応答を併せて確認する（共通表示の方向を変更） | [0291](../0291-rc-beam-hinge-sign.md) |
| [0235](../0235-rc-joint-ds-shear.md) | RC柱梁接合部のDs算定時の保証設計にRC規準の許容せん断力を用いる（変更部分：Q234の梁降伏時点に断面応答の条件を追加） | [0236](../0236-rc-beam-end-yield-evidence.md) |
| [0232](../0232-rc-wall-ds-shear-adopted-step.md) | RC耐力壁のせん断終局を照査してからDs算定時の応力を選定する（変更部分：Q213の非崩壊階の設計用Dsの採用条件） | [0241](../0241-rc-noncollapsed-story-design-ds.md) |
| [0219](../0219-eccentricity-seismic-force-resultant.md) | 偏心率の作用位置は既定で標準地震荷重の層せん断力の合力から求める | [0270](../0270-story-indicator-options.md) |
| [0218](../0218-stiffness-ratio-translational-analysis.md) | 剛性率は既定で並進架構の専用解析で評価する | [0270](../0270-story-indicator-options.md) |
| [0136](../0136-coupled-story-rigidity.md) | 設計用偏心率は通常の直交架構で並進架構の層下端切断力と共通層間変位を使う。連成層の参考値は剛床応答による | [0185](../0185-remove-attached-plates.md)、[0188](../0188-planar-lumped-mass-single-diaphragm.md)、[0269](../0269-orthogonal-frame-eccentricity.md) |
| [0133](../0133-column-horizontal-force-section.md) | 柱別の剛性と比較用の長期軸力重心。上下階 SL 間の経路・上階 SL 直下の切断力・ねじれによる相殺。設計用偏心率は後続へ | [0136](../0136-coupled-story-rigidity.md)、[0185](../0185-remove-attached-plates.md)、[0188](../0188-planar-lumped-mass-single-diaphragm.md)、[0219](../0219-eccentricity-seismic-force-resultant.md) |
| [0074](../0074-pushover-physical-support-resistance.md) | 増分性能曲線を物理支持反力から回復し、層切断面力と区別する | — |
| [0049](../0049-purpose-specific-story-evaluation.md) | 目的別確定評価点と層切断面力を保持する | — |
| [0041](../0041-holding-result-input-validity.md) | 保有水平耐力・検定・時刻歴の生成入力の照合。分割大梁の再検定を除く | [0184](../0184-single-element-frame-members.md) |
