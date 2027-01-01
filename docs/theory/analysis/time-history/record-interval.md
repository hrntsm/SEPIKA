# 詳細記録のフレーム間引き（record_every）

立体架構の[線形時刻歴](linear.md)と[非線形時刻歴](nonlinear.md)で、詳細フレームを何ステップごとに残すかを指定します。積分刻みと最大応答の集計には影響しません。質点系には適用しません。

## SEPIKAの記録間隔

[入力点数](initial-state.md)を \\(N\\)、積分分割数を \\(n\\) とすると、全積分区間数は \\(T=n(N-1)\\) です。

| 記録間隔の指定 | 詳細フレームを残すステップ |
|---|---|
| 0（既定） | 次式で決める間隔 \\(k\\) の倍数と最終ステップ |
| 1 | 初期点を含む全 \\(T+1\\) 点 |
| 2以上 | 指定した間隔の倍数と最終ステップ |

\\[
k = \max\left(1, \left\lfloor T / 1000 \right\rfloor\right)
\\]

初期点はステップ0です。最終ステップが間隔の倍数であっても、二重には記録しません。

- 5区間で間隔3を指定すると、ステップ0、3、5の3点を残します。
- 1,999区間で自動設定にすると間隔は1で、2,000点を残します。1,000点は上限ではありません。

## 詳細記録がない場合

| 解析 | 時刻列と詳細記録を作らない条件 |
|---|---|
| 線形 | 拘束を反映した後の独立自由度が0 |
| 非線形 | 節点も要素もない場合。全節点が固定されていても、部材があれば[部材応力を記録](nonlinear.md) |

どちらも時刻列は空で、節点変位の最大値と層間変形角は0を返します。

## 時系列と最大応答の違い

| 記録 | 集計する時刻 | 記録する量 |
|---|---|---|
| 詳細フレーム | 間引き後 | 全節点変位、部材両端の内力（最小・最大の \\(\xi\\)）、[層応答](story-response.md) |
| 代表応答 | 全確定時刻 | 代表節点の相対変位、ベースシア、最上階の層間変形角 |
| 最大応答 | 全確定時刻 | 節点変位、層間変形角、層せん断力とその係数、階絶対加速度、階速度、階変位の絶対値最大 |
| 部材内力の包絡値 | 全確定時刻 | 中間を含む全評価断面で、各成分の絶対値が最大の値を符号付きで保持 |
| 軸力が極値のときの内力 | 全確定時刻 | 評価位置ごとに引張側・圧縮側の軸力が極値を取る時刻と、その時刻の内力分布。0を除き、同値なら最初の時刻を採用 |

例えばステップ2で軸力が最大になる場合、間隔3で残した詳細フレームだけからは、その最大値を読み取れません。包絡値と軸力の極値の記録には反映されます。

<div class="impl-ref">

**実装参照**　記録間隔の既定値と適用は `crates/sepika-job/src/settings.rs` と `crates/sepika-job/src/compute.rs`。間引きと最大応答は `ThRecorder::record_step`（`crates/sepika-solver/src/dynamic/timehistory/recording.rs`）、軸力の極値は `SignedForcePeaks`（`crates/sepika-solver/src/dynamic/timehistory/result.rs`）。

空の応答を返す経路は `crates/sepika-solver/src/dynamic/timehistory/linear.rs`、`crates/sepika-solver/src/dynamic/timehistory/nonlinear.rs`、`crates/sepika-solver/src/dynamic/timehistory/common.rs`。

</div>
