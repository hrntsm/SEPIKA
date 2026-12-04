# 振動特性係数 Rt

[地震力](../01_地震力.md)の項目一覧

振動特性係数 Rt は、昭和 55 年建設省告示第 1793 号 第 2 に基づき、地盤種別ごとの卓越周期 Tc によって 3 つに場合分けして算定します。

**算定式**

\\[ R\_t = \begin{cases} 1.0 & (T < T\_c) \\\\ 1 - 0.2 (T/T\_c - 1)^2 & (T\_c \le T < 2T\_c) \\\\ 1.6 T\_c/T & (2T\_c \le T) \end{cases} \\]

<div class="impl-ref">

**実装参照**：`crates/sepika-load/src/ai.rs`。

</div>
