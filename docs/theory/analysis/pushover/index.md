# 増分解析（プッシュオーバー解析）

保有水平耐力を求めるため、漸増静的（プッシュオーバー）解析を行います。画面上の表記は「増分解析」です。
Ai 分布に基づく水平荷重を段階的に増やし、各ステップの変位は釣合いから求めます。

## SEPIKAの算定・適用条件

増分解析では長期荷重による軸力と材料非線形を扱います。**P–Δによる二次効果は適用範囲外です。** P–Δの省略により、圧縮軸力に伴う変形・応力の増大や安定性の低下を過小評価することがあります。

## 項目一覧

- [実行条件](requirements.md)
- [採用する水平荷重](horizontal-load.md)
- [長期荷重の初期載荷](gravity-preload.md)
- [終了目標と増分の刻み](step-size.md)
- [釣合い反復と解析経過の最大値](equilibrium.md)
- [収束・打切りと利用可能な結果](convergence.md)
- [解析前の入力チェック](input-checks.md)
- [崩壊機構判定](mechanism.md)
- [耐震壁への適用](walls.md)
- [部材応答履歴の記録](member-history.md)
- [曲げヒンジ判定（Mc・My・終局）](flexural-hinge.md)
- [部材塑性率](ductility.md)
- [せん断降伏判定（Qy）](shear-yield.md)
- [確定状態の層力履歴と目的別採用](story-forces.md)
