# 釣合い反復と解析経過の最大値

## 釣合い反復

SEPIKAでは、長期荷重の初期載荷と水平荷重の増分に、1回の試行につき最大50回のNewton反復を使います。
接線剛性 \\(K_t\\) と残差 \\(r\\) から、変位・回転の補正量 \\(\delta u\\) を求めます。

\\[
 K_t \delta u = r,\qquad r=f_{\mathrm{ext}}-f_{\mathrm{int}}
\\]

- \\(f_{\mathrm{ext}}\\) は試行中の荷重に対応する外力です。
- \\(f_{\mathrm{int}}\\) は要素内力と支持ばねの内力の和です。
- 力は N、モーメントは N·mm、変位は mm、回転は rad です。

**収束条件**　拘束を反映して縮約した残差と外力について、次の式で判定します。等号の場合は未収束です。

\\[
 \lVert r\rVert_2 < 10^{-6}\max(\lVert f_{\mathrm{ext}}\rVert_2,1)
\\]

ノルムは、並進力と回転モーメントを上記の単位の数値で二乗和し、平方根を取ります。
通常の水平載荷では、初回の残差がゼロでなければ、しきい値未満でも少なくとも1回は補正します。

## 解析経過の最大ベースシア

[載荷方向](horizontal-load.md)に合わせて各ステップのベースシアの符号をそろえ、ゼロを下限に最大値を求めます。

\\[
 V_{\mathrm{base,max}}=\max\left(0,\max_{i\in\mathcal C} s\\,V_{\mathrm{base},i}\right)
\\]

- \\(\mathcal C\\) は性能曲線に記録した確定ステップの集合です。[未収束で打ち切った試行](convergence.md)は含みません。
- \\(s\\) は正加力で \\(+1\\)、負加力で \\(-1\\) です。
- \\(V_{\mathrm{base},i}\\) はステップ \\(i\\) の符号付きベースシアです。

例えば、負加力で −90、−115、−108 kN が記録されていれば、最大ベースシアは **115 kN** です。
[保有耐力比較用の評価点](../../../design/seismic/horizontal-capacity/selection.md)で使う各層の \\(Q_u\\) は、[全階に共通する一つの確定点の層切断面力](story-forces.md)から求めます。

<div class="impl-ref">

**実装参照**　`crates/sepika-solver/src/nonlinear/pushover/driver.rs`、`crates/sepika-solver/src/common/newton.rs`、`crates/sepika-solver/src/nonlinear/pushover/step_record.rs`。

</div>
