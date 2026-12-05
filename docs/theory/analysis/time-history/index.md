# 時刻歴応答解析

地動に対する変位・速度・加速度と部材応答を、Newmark平均加速度法で時刻ごとに求めます。非線形では各時刻の復元力と釣合いをNewton反復で評価します。

## 項目一覧

- [実行条件とモデル](models.md)
- [入力時刻と初期状態](initial-state.md)
- [線形時刻歴（Newmark-β）](linear.md)
- [非線形時刻歴（Newmark-β ＋ Newton-Raphson）](nonlinear.md)
- [入力方向と位相差入力](ground-motion.md)
- [質点系（串団子）非線形時刻歴](lumped-mass.md)
- [層応答の集計](story-response.md)
- [詳細記録のフレーム間引き（record_every）](record-interval.md)
- [全区間の実行と完了結果の保存](completion.md)
- [代表応答波形の繰返し計数](cycle-count.md)
