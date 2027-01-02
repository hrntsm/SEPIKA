# 荷重・重量・静的応答

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0339](../0339-member-weight-settings.md) | 自重算定条件を入力材で解決し、付加重量を自重と共に集計する | — |
| [0338](../0338-load-positions.md) | 床荷重の登録と入力材上の荷重位置を解析区間から独立して保持する | — |
| [0309](../0309-steel-mass-reduction-applies-to-distributed-mass.md) | 鉄骨重量割増率を要素分布質量と断面回転慣性へも適用し、負の補正質量を切り上げず停止する | — |
| [0283](../0283-secondary-floor-transfer.md) | 床板の支持辺への分配検査と部分載荷・直接分配ゼロの小梁検定 | — |
| [0267](../0267-story-weight-and-ground.md) | 柱の設計重量、小梁上の壁・壁版の階配分と地下階がない場合の地盤面 | — |
| [0266](../0266-floor-load-and-stiffness.md) | 床板の分配、外周、小梁の高さとRC大梁の剛性 | — |
| [0262](../0262-section-selection-and-reuse.md) | 主架構の集中荷重点で検定項目ごとに切断側を採用する | — |
| [0261](../0261-design-execution.md) | 荷重組合せ ID と解析・検定の対応。検証済み静的入力と荷重状態の共有 | — |
| [0258](../0258-static-case-design.md) | ケース別の解析応答から検定用の応力を組み立てる | — |
| [0200](../0200-use-consistent-load-projection-cutoff.md) | 等価節点力と検定用の断面力回復で方向成分の打ち切りを共有する | — |
| [0082](../0082-full-long-term-initial-load.md) | 長期初期状態を全量1回の静的求解で確定する | [0371](../0371-common-initial-equilibrium.md) |
| [0077](../0077-beam-centerline-slab-upstand.md) | 梁の床板嵩上げを中心線上端と水平投影幅で算定する | — |
| [0050](../0050-wall-weight-purpose-partitions.md) | 壁版の物理総量からDL支持と地震用階帯を独立生成する | — |
| [0046](../0046-polygon-floor-finite-segment-integration.md) | 全周支持の凹形床を有限線分最近接と境界実面積で分配し、モデル差と格子誤差を区別する | — |
| [0043](../0043-member-load-explicit-extent.md) | 部材荷重の全長追従は強度を保持する明示属性とする | — |
| [0040](../0040-damper-total-weight-and-mass-source.md) | ダンパーの直接入力総重量。マルチスプリングへの適用を除く | [0179](../0179-single-member-nonlinear-analysis-setting.md) |
| [0035](../0035-lumped-mass-physical-mass.md) | 質点系の層質量を物理質量相当へ統一する | — |
| [0033](../0033-steel-design-weight-vs-physical-mass.md) | 鋼材の設計重量と物理質量の区別。交換入力・数量積算・SRC・CFT 固有の扱いを除く | [0187](../0187-remove-quantity-takeoff.md)、[0183](../0183-remove-src-cft.md)、[0141](../0141-remove-st-bridge.md) |
| [0029](../0029-live-load-four-purposes.md) | 積載荷重を床用・小梁用・大梁用・地震力用の 4 区分とする | — |
| [0018](../0018-explicit-gravity-supports.md) | 床板単位の荷重分配、二次部材の剛性除外と逐次伝達、壁自重の支持辺と端部負担率。地震用階配分は後続へ | [0050](../0050-wall-weight-purpose-partitions.md) |
| [0015](../0015-cantilever-secondary-members.md) | 片持ち小梁は支持条件で表し、基端モーメントは伝達しない | — |
