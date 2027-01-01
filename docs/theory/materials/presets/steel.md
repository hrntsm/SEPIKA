# 鋼材プリセット

[標準材料（プリセット）一覧](../04_標準材料一覧.md)の項目一覧

基準強度 F [N/mm²] は、JIS 規格品では板厚 t による区分があります。

| 名称 | 区分 | F（t≦40mm） | F（40mm＜t≦100mm） |
|------|------|-------------|---------------------|
| SS400 | 一般構造用圧延鋼材（JIS G3101） | 235 | 215 |
| SN400 | 建築構造用圧延鋼材（JIS G3136） | 235 | 215 |
| SM400 | 溶接構造用圧延鋼材（JIS G3106） | 235 | 215 |
| SM490 | 溶接構造用圧延鋼材（JIS G3106） | 325 | 295 |
| SN490 | 建築構造用圧延鋼材（JIS G3136） | 325 | 295 |
| [BCR295](#bcr295に含める認定製品) | 建築構造用冷間ロール成形角形鋼管（大臣認定品） | 295 | ― |
| BCP235 | 建築構造用冷間プレス成形角形鋼管（大臣認定品） | 235 | ― |
| TMCP325 | 建築構造用 TMCP 鋼材 490N 級（大臣認定品の一般名） | ― | 325 |
| TMCP355 | 建築構造用 TMCP 鋼材 520N 級（同上） | ― | 355 |
| TMCP385 | 建築構造用 TMCP 鋼材 550N 級（同上） | 385 | 385 |
| TMCP440 | 建築構造用 TMCP 鋼材 590N 級（同上） | 440 | 440 |
| SA440 | 建築構造用高性能 590N/mm² 鋼材（大臣認定品） | 440 | 440 |
| LY100 | 建築構造用低降伏点鋼材 100N 級（大臣認定品） | 80 | ― |
| LY225 | 建築構造用低降伏点鋼材 225N 級（大臣認定品） | 205 | ― |

- TMCP 鋼材は認定範囲内で同じFを使います。自動算定の板厚範囲は、下記の製品と認定条件に従います。
- プリセットの `Fy` には材種ごとの公称値を登録します。許容応力度検定では
  材料名から板厚区分込みの F を都度解決するため、板厚 40 mm 超の
  断面には低減後の F が適用されます（[鋼材（F 値・許容応力度・座屈）](../../../design/allowable/01_03_鋼材の許容応力度.md#鋼材f-値許容応力度座屈) 参照）。
- SM520（355/335/325 の3区分、有効板厚100 mm以下）、SS490、STK400/490、STKN400/490、STKR400/490、SNR400/490、SSC400、SWH400、BCP325もプリセットから選べます。
- 保有水平耐力計算では、対象部位の実板厚から求めたFに材種の固定係数を掛けます。例えばSS400の50 mm材は、一次設計で215 N/mm²、保有水平耐力計算で236.5 N/mm²です。 [増分解析の材料強度](../../analysis/pushover/input-checks.md#材料強度割増)

<div class="impl-ref">

**実装参照**　基準強度 F の板厚区分込みの解決は `sepika_core::material_grade::{steel_f_value, steel_f_value_prefix}`（`crates/sepika-core/src/material_grade.rs`）が行います。

</div>

## BCR295に含める認定製品

### 告示・製品資料による適用条件

平成12年建設省告示第2464号第一第二号の認定鋼材は、種類と品質に応じて指定された許容応力度用の基準強度を用います。JFEスチールのBCR295とJBCR295は、次の板厚範囲でともに基準強度295 N/mm²です。

JBCR295の設計上の扱いは、同社資料が示す日本建築センター評定（BCJ 評定-ST0216）によります。[告示第2464号](https://www.mlit.go.jp/notice/noticedata/pdf/201703/00006510.pdf)・[JFEスチールの製品・認定情報](https://www.jfe-steel.co.jp/products/building/square/bcr295_jbcr295.html)

| 認定製品の種類の記号 | JFEスチールが公表する板厚範囲 |
| --- | --- |
| BCR295 | 6 mm以上22 mm以下 |
| JBCR295 | 22 mm超28 mm以下 |

### SEPIKAの算定・適用条件

鋼材リストでは、上表のBCR295とJBCR295を共通の **BCR295** として選び、板厚6〜28 mmに基準強度295 N/mm²を用います。

材料名をJBCR295とした場合も、同じ分類で算定します。設計者は、実際に使用する製品の認定書で板厚、断面寸法、用途などの適用条件を確認します。

## SM520 系列の基準強度と適用限界

SM520B・SM520C の基準強度 F は、平成12年建設省告示第2464号第一一の表を採用します。
種類記号を伴わないSM520はアプリ内の系列名であり、告示の完全な種類記号 B/C と区別します。
材料の名称認識は前後空白を除く完全一致で、大小文字を区別します。

| 有効な製品板厚 t [mm] | F [N/mm²] |
|---|---:|
| 0 < t ≤ 40 | 355 |
| 40 < t ≤ 75 | 335 |
| 75 < t ≤ 100 | 325 |
| t > 100 | 未算定 |

0・負値・非有限値は有効厚さではありません。100 mm超を最終区分へ外挿せず、材料の明示 fy、主材料の fy、235 N/mm²等の既定値でも補完しません。

対象の通常S検定、接合部のH梁/壁側柱鋼材、部材ランク・保有水平耐力、複合断面ファイバー材料は、範囲外を理由付き未算定または入力エラーとして扱います。

全対象の鋼材について、材料名と実板厚から設計用基準強度を確定できることを確認します。
準備計算の部材ランクは判定不可と理由を示します。通常検定の未算定は検定比0の合格ではなく、帳票でも理由と未算定件数を保持します。

出典は[発出省の告示2464本文](https://www.mlit.go.jp/notice/noticedata/pdf/201703/00006510.pdf#page=3)のPDF3頁の表とPDF6頁の表注（JIS G3106-1999の種類記号）です。
この統合本文の改正記載は平成19年告示623までです。

[令和元年国土交通省告示203第18条](https://www.mlit.go.jp/common/001294787.pdf#page=43)のPDF43–45頁は日本工業規格から日本産業規格への用語改正であり、この数値欄を変更していません。
[日本法令索引の沿革](https://hourei.ndl.go.jp/simple/detail?current=-1&lawId=0000088677)と合わせて照合しています。

355/335の2区分で扱う方式に対し、現在の標準Fには告示の3区分を採用します。75 mm超335を採用する認定・製品限定条件や上限は未確認です。
鋼板・圧延H/極厚H・溶接組立材の素材は完全な種類記号と適用規格を確認してください。

認定TMCP等の個別指定FをSM520B/Cへ一般化しません。
正式な現行JIS原本の全製品・全厚みの確認は未実施であり、JIS最小降伏点の16 mm区分や365 N/mm²をこの法令Fに混入しません。

小梁・仕口パネルで用いる板厚と柱の選択、材料強度割増係数の適用は、それぞれの計算条件に従います。この強度表だけから用途別の採用板厚を決めないでください。

## SA440とTMCP440の材料強度

### 告示・設計資料の要求

平成12年建設省告示第2464号第三第一号は、第一の表に掲げるJIS適合の構造用炭素鋼等について、材料強度の基準値に表の1.1倍以下を使うことを認めています。第三第二号に該当する大臣認定鋼材には、種類と品質に応じて指定された数値を用います。[告示第2464号](https://www.mlit.go.jp/notice/noticedata/pdf/201703/00006510.pdf)

SA440B・SA440Cは、設計指針2.2.2の表2.2.3・表2.2.4で、材料強度の基準値440 N/mm²の1.05倍以下を使えるとされています。

TMCP440に該当するJFEスチールのHBL440B・HBL440Cも、同社の便覧4-1で1.05倍以下とされています。製品に適用する材料強度は指定書を確認してください。[日本鉄鋼連盟のSA440設計指針](https://www.jisf.or.jp/info/book/SA440.pdf#page=14)・[JFEスチールの鋼構造設計便覧](https://www.jfe-steel.co.jp/products/building/assets/pdf/binran/binran_chapter04.pdf#page=2)

### SEPIKAの算定・適用条件

SA440・TMCP440の基準強度は440 N/mm²です。保有水平耐力計算の材料強度には、その1.05倍の462 N/mm²を用います。 [材料強度の割増と入力条件](../../analysis/pushover/input-checks.md#材料強度割増)

自動算定はSA440・TMCP440の鋼板厚19〜100 mmを対象とします。これらの鋼材名を割り当てた円形鋼管は理由付きで未算定とします。 [JFEスチールの認定製品一覧](https://www.jfe-steel.co.jp/products/building/assets/pdf/binran/binran_chapter01.pdf#page=3)

## 認定鋼材の材料強度

### 指定書・製品資料の適用条件

平成12年建設省告示第2464号第三第二号に基づき、認定鋼材の材料強度には種類と品質に応じた指定値を用います。以下の製品資料・指定書では、表に示す基準強度の1.1倍以下を使用できます。

実際に使用する製品の製造所、板厚・断面寸法、用途などは、その製品の認定書・指定書で確認してください。

| リストの一般名 | 出典で確認した製品と条件 | 基準強度 F [N/mm²] | 1.1F [N/mm²] | 根拠 |
| --- | --- | ---: | ---: | --- |
| BCR295 | JFEスチールのBCR295・JBCR295。[製品別の板厚範囲](#bcr295に含める認定製品)に従う | 295 | 324.5 | [JFEスチールの設計指標](https://www.jfe-steel.co.jp/products/building/assets/pdf/square/jbcr385_reaflet.pdf#page=2) |
| BCP235 | BCP235の冷間プレス成形角形鋼管。SKテーパーユラム-BCPは認定MSTL-0045の条件、セイケイのBCP235は板厚12〜40 mmなど製品規格の条件に従う | 235 | 258.5 | [SKテーパーユラム-BCP指定書](https://www.kobelco.co.jp/products/steel-aluminum/plate/construction/pdf/MSTL-0045.pdf#page=2)・[セイケイ製品規格](https://www.seikeicolumn.co.jp/wp/wp-content/themes/seikei2021/pdf/technology.pdf?20250807-0000=#page=6) |
| BCP325 | BCP325の冷間プレス成形角形鋼管。SKテーパーユラム-BCPは認定MSTL-0045の条件、セイケイのBCP325は板厚12〜40 mmなど製品規格の条件に従う | 325 | 357.5 | [SKテーパーユラム-BCP指定書](https://www.kobelco.co.jp/products/steel-aluminum/plate/construction/pdf/MSTL-0045.pdf#page=2)・[セイケイ製品規格](https://www.seikeicolumn.co.jp/wp/wp-content/themes/seikei2021/pdf/technology.pdf?20250807-0000=#page=6) |
| TMCP325 | HBL325B・Cの鋼板。製造所・板厚は製品の認定条件に従う | 325 | 357.5 | [JFEスチールの鋼構造設計便覧4-2](https://www.jfe-steel.co.jp/products/building/assets/pdf/binran/binran_chapter04.pdf#page=2) |
| TMCP355 | HBL355B・Cの鋼板。製造所・板厚は製品の認定条件に従う | 355 | 390.5 | [JFEスチールの鋼構造設計便覧4-2](https://www.jfe-steel.co.jp/products/building/assets/pdf/binran/binran_chapter04.pdf#page=2) |
| TMCP385 | HBL385B・Cの鋼板は板厚19〜100 mm、HBL385B-Lの鋼板は12〜19 mm | 385 | 423.5 | [JFEスチールの鋼構造設計便覧4-2](https://www.jfe-steel.co.jp/products/building/assets/pdf/binran/binran_chapter04.pdf#page=2)・[HBL385の適用板厚](https://www.jfe-steel.co.jp/products/building/atsuita/hbl385.html) |
| LY100 | 建築構造用低降伏点鋼材のJFE-LY100鋼板 | 80 | 88 | [低降伏点鋼材の指定書](https://www.jfe-steel.co.jp/products/building/assets/pdf/technical/mstl-0132.pdf#page=2) |
| LY225 | 建築構造用低降伏点鋼材のJFE-LY225鋼板 | 205 | 225.5 | [低降伏点鋼材の指定書](https://www.jfe-steel.co.jp/products/building/assets/pdf/technical/mstl-0132.pdf#page=2) |

上表のLY225は鋼板に適用します。JFE-LY225S鋼管は、メーカー資料で1.1倍規定の適用外とされています。[JFEスチールの鋼構造設計便覧4-2](https://www.jfe-steel.co.jp/products/building/assets/pdf/binran/binran_chapter04.pdf#page=2)

### SEPIKAの算定・適用条件

上表の条件に該当する製品は、リストの一般名を選びます。一次設計の基準強度はF、保有水平耐力計算の材料強度は1.1Fです。 [材料強度の割増と入力条件](../../analysis/pushover/input-checks.md#材料強度割増)

BCP235・BCP325は実板厚12〜40 mmの角形鋼管を対象とします。C種の適用には16 mm以上など製品固有の条件があるため、実製品の種類記号と認定範囲は設計者が確認します。 [セイケイのBCP235製品規格](https://www.seikeicolumn.co.jp/productinformation/bcp235/)・[神戸製鋼所のBCP325製品規格](https://www.kobelco.co.jp/products/steel-aluminum/plate/construction/pdf/bcp325.pdf)

TMCP325・TMCP355は40 mm超100 mm以下、TMCP385は12〜100 mmの鋼板を対象とします。

LY100・LY225は6〜40 mmの鋼板製品として扱います。これらの鋼材名を割り当てた円形鋼管は理由付きで未算定とします。 [JFEスチールのTMCP製品規格](https://www.jfe-steel.co.jp/products/building/assets/pdf/atsuita/355-kikaku.pdf)・[JFEスチールの低降伏点鋼板製品規格](https://www.jfe-steel.co.jp/products/building/assets/pdf/atsuita/ly100_225-kikaku.pdf)

## 鋼材名の対応範囲

標準物性と基準強度Fは、対応する分類名または下表の種別記号を付けた名称だけから解決します。
前後空白は除き、大文字小文字を区別します。内部空白や余分な文字は許可しません。

| 分類名 | 対応する種別記号 |
|---|---|
| SM400 | A・B・C |
| SM490 | A・B・C・YA・YB |
| SM520 | B・C |
| SN400 | A・B・C |
| SN490 | B・C |
| STKN400 | B・W |
| STKN490 | B |
| SNR400 | A・B |
| SNR490 | B |

分類名だけのSM400・SM490等は、アプリ内の分類として使用できます。

SS400/490、STK400/490、STKR400/490、SSC400、SWH400、BCR295（共通名）、BCP235/325、
TMCP325/355/385/440、SA440、LY100/225は分類名だけを認識します。

これは全JIS鋼種の一覧ではありません。SM400YA・SM400YB・SM400XYZ・SN400XYZは未対応です。
SM400とSM490では、上表に示す種類記号を区別して認識します。

上表の名称認識は、SM490YA/YB等の種類別・全厚みのF値を保証するものではありません。
F値は分類名ごとの表を使用します。

通常鋼部材・鋼小梁・S接合部の検定では、SM520系列、およびSS・SM・SN・STK・STKN・STKR・SNRの400/490系列、SSC400・SWH400の100 mm超を入力エラーとします。

その他の材料や計算経路を含む全製品・全厚みの適用を保証するものではありません。この計算では 100 mm を超えても表の最終区分値を使います。100 mm 超の適用根拠は別途確認が必要です。

通常鋼部材・鋼小梁・S柱梁接合部の検定は、[F値の選択と入力条件](../../../design/allowable/01_03_鋼材の許容応力度.md#鋼材のf値と入力条件)に従い、材料不備を235 N/mm²で補完しません。解析用終局耐力は各経路の条件に従います。
保有水平耐力計算でも、対応済み名称から基準強度と固定係数を決めます。

対応リスト外の鋼材は、材料名と理由を示します。材料欄の公称Fyは時刻歴応答解析などの材料物性です。対応リスト外の鋼材は、その公称Fyで[増分応答の確認](../../analysis/pushover/input-checks.md#材料強度割増)ができます。

<div class="impl-ref">

**実装参照**　鋼材名の対応判定は `sepika_core::material_grade::steel_grade_base`（`crates/sepika-core/src/material_grade.rs`）、標準物性は `sepika_core::standard_material::standard_material_properties`（`crates/sepika-core/src/standard_material.rs`）が解決します。

</div>
