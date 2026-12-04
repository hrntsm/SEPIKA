# Menegotto–Pinto 鋼材・鉄筋モデル

[一軸材料構成則（ファイバー断面用）](../01_一軸材料構成則.md)の項目一覧

このモデルは、バウシンガー効果を滑らかに表現する Menegotto & Pinto (1973) の2漸近線を
結ぶ遷移曲線を基本式とし、反転時の漸近線交点の更新則・曲率パラメータの劣化則・
等方硬化則は Filippou, Popov & Bertero (1983, EERC 83-19) を基に以下の形を採用します。原式との確認範囲は[出典の対応表](sources.md)に示します。**ファイバー断面の鋼材・主筋の既定材料**です。
ファイバー断面は降伏進展を追うことが目的のため、鋼材・主筋の降伏点が未設定のモデルは
非線形解析の入力チェックがエラーで停止します（弾性で代替しません）。

**既定パラメータ**: \\( R_0=20,\ a_1=18.5,\ a_2=0.15 \\) はFilippou 1983の使用値と一致します。
\\( b=0.01 \\)、\\( a_3=0,\ a_4=1 \\) はSEPIKAの既定です（等方硬化なし）。
原式との対応、Rの下限処理、等方硬化の確認範囲は[採用式と出典の対応](sources.md)に示します。

### 遷移曲線（正規化形）

正規化ひずみ \\( \varepsilon^\ast = (\varepsilon - \varepsilon\_r)/(\varepsilon\_0 - \varepsilon\_r) \\)
（\\( (\varepsilon\_r,\sigma\_r) \\) は直前の反転点、\\( (\varepsilon\_0,\sigma\_0) \\) は現在の
分枝の漸近線交点）に対し:

\\[ \sigma^\ast = b \cdot \varepsilon^\ast + (1 - b) \cdot \varepsilon^\ast/(1 + |\varepsilon^\ast|^R)^{1/R} \\]

\\[ \sigma = \sigma\_r + (\sigma\_0 - \sigma\_r) \cdot \sigma^\ast \\]

### 漸近線交点の更新（Filippou 1983 の反転則）

反転が生じるたびに、反転点 \\( (\varepsilon\_r,\sigma\_r) \\)（直前に収束した載荷点のひずみ・応力）を
通る勾配 \\( E \\) の弾性直線と、載荷方向側の降伏漸近線（勾配 \\( b \cdot E \\)、等方硬化で
シフト）との交点を新しい \\( (\varepsilon\_0,\sigma\_0) \\) とします。引張方向へ載荷を
開始する場合:

\\[ \varepsilon\_0 = \frac{f\_y \cdot \mathrm{shft} - bE \cdot \varepsilon\_y \cdot \mathrm{shft} - \sigma\_r + E \cdot \varepsilon\_r}{E - bE} \\]

\\[ \sigma\_0 = f\_y \cdot \mathrm{shft} + bE \cdot (\varepsilon\_0 - \varepsilon\_y \cdot \mathrm{shft}) \\]

\\( \varepsilon_y=f_y/E \\) です。圧縮方向への載荷開始では、降伏漸近線を負側に置きます。反転点の座標は符号付きのまま用います。

\\[ \varepsilon_0=\frac{-f_y\cdot\mathrm{shft}+bE\cdot\varepsilon_y\cdot\mathrm{shft}-\sigma_r+E\cdot\varepsilon_r}{E-bE} \\]

\\[ \sigma_0=-f_y\cdot\mathrm{shft}+bE\cdot(\varepsilon_0+\varepsilon_y\cdot\mathrm{shft}) \\]

### 曲率パラメータ R の劣化則

\\[ \xi = |\varepsilon\_{pl} - \varepsilon\_0|/\varepsilon\_y \\]

（\\( \varepsilon\_{pl} \\) は載荷方向側の履歴極値ひずみ：引張方向への分枝では経験最大ひずみ
\\( \varepsilon\_{max} \\)、圧縮方向への分枝では経験最小ひずみ \\( \varepsilon\_{min} \\)）

\\[ R = \max(R\_0 - a\_1 \cdot \xi/(a\_2 + \xi),\ 1) \\]

### 等方硬化則

降伏漸近線を以下の shft 倍にシフトします。

\\[ \mathrm{shft} = 1 + a\_3 \cdot \left(\frac{\varepsilon\_{max} - \varepsilon\_{min}}{2 \cdot a\_4 \cdot \varepsilon\_y}\right)^{0.8} \\]

\\( a\_3 = 0 \\) のとき等方硬化は無効です（既定）。

### ゼロ応力近傍と大ひずみでの数値評価

反転後のゼロ応力近傍では、反転点応力と遷移曲線の応力が相殺します。
ここでは同じ構成式を直線部と遷移差に分け、微小な遷移差を保持して評価します。
\\( d=\varepsilon_0-\varepsilon_r \\)、\\( g=(\sigma_0-\sigma_r)/d \\)、
\\( x=(\varepsilon-\varepsilon_r)/d \\)、\\( h=(1+|x|^R)^{-1/R}-1 \\) とすれば、元式は

\\[ \sigma=g\varepsilon+(\sigma_r-g\varepsilon_r)+(1-b)g(\varepsilon-\varepsilon_r)h \\]

と同値です。大きい \\( |x| \\) では差の形による再相殺とべき乗のオーバーフローを避け、
遷移成分を \\( \operatorname{sgn}(x)(1+|x|^{-R})^{-1/R} \\) として評価します。
反転点の更新・履歴・パラメータ・応力曲線・接線の数学的定義は同じです。
微小な応力やひずみをゼロへ丸めたり、材料の釣合い許容誤差を緩めたりする扱いではありません。
