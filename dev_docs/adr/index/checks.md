# 断面検定・結果の集約

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0360](../0360-girder-runs.md) | 大梁の一本材の指定、分割材ごとの検定とハンチ内の照査断面 | — |
| [0359](../0359-slab-span-basis.md) | 周辺固定床の新規配筋は梁芯間を既定にし、内法も選べるようにする | — |
| [0358](../0358-fixed-slab-reinforcement.md) | 周辺固定を明示した長方形床の長期曲げと指定配筋の照合。検定スパンの選択と既定値は後続へ | [0359](../0359-slab-span-basis.md) |
| [0355](../0355-approved-main-rebar.md) | 大臣認定主筋の長期・短期の許容応力度とRC梁・柱のQD1 | — |
| [0259](../0259-combination-checks.md) | 一括検定の対象と支配組合せの集約。結果の保持・照合と設計案比較は後続へ | [0261](../0261-design-execution.md)、[0260](../0260-single-project-model.md) |
| [0199](../0199-explicit-section-force-availability.md) | 通常の断面検定は有限な断面力と理由付きの欠落を区別する | — |
| [0198](../0198-section-check-point-load-sides.md) | 集中荷重点と一致する検定断面では断面力が存在する各側を検定する（変更部分：主架構での切断側の採用単位） | [0262](../0262-section-selection-and-reuse.md) |
| [0197](../0197-normal-check-center-within-faces.md) | フェース間の外にある材中央は断面検定に用いない（変更部分：集中荷重点と検定位置が一致する場合の共通規則のみ） | [0198](../0198-section-check-point-load-sides.md) |
| [0189](../0189-member-torsion-outside-design-checks.md) | 材軸ねじりを部材検定の対象にしない | [0282](../0282-steel-frame-checks.md) |
| [0182](../0182-normal-design-check-sections.md) | 大梁・柱・独立鋼間柱・鋼小梁の指定断面。RC柱の長期せん断、H形鋼梁の補剛区間と許容値。分割指定と補剛入力は後続へ | [0184](../0184-single-element-frame-members.md)、[0211](../0211-derive-girder-bracing-positions-from-secondary-beams.md) |
| [0174](../0174-steel-column-static-braced-span.md) | 上下対称H形鋼柱の通常検定は同じ補剛区間全体で照査する（変更部分：通常断面検定の需要位置のみ） | [0182](../0182-normal-design-check-sections.md) |
| [0171](../0171-rc-column-real-girder-face.md) | RC柱の実材端面の静的応答と長期せん断の割増係数。検定位置と短期地震時 QD1 の軸力・内法高さは後続へ | [0192](../0192-rc-column-qd1-clear-height.md)、[0182](../0182-normal-design-check-sections.md) |
| [0164](../0164-rc-beam-qd1-eccentric-material-end.md) | 偏心で実柱面を取れないRC梁端は実材端で検定する（変更部分：時刻歴の断面検定・継手とハンチ端・QAの断面力・Q0の支点） | [0180](../0180-remove-time-history-section-checks.md)、[0184](../0184-single-element-frame-members.md)、[0205](../0205-rc-beam-short-term-shear-corresponding-actions.md)、[0214](../0214-rc-beam-q0-clear-span-supports.md) |
