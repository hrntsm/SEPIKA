# 階絶対加速度・階速度・階変位

[層応答の集計](../story-response.md)の項目一覧

階に属する節点の質量加重平均です（質量が全節点ゼロの階は単純平均）。加速度は絶対加速度（相対加速度＋地動加速度）、速度・変位は相対値です。

\\[ \bar{a}\_i = \dfrac{\sum\_{\text{dof} \in \text{階} i} m\_{\text{dof}} \left( \ddot{u}\_{\text{dof}} + \ddot{x}\_g \right)}{\sum\_{\text{dof} \in \text{階} i} m\_{\text{dof}}} \\]
