# 解析理論

計算結果から根拠をたどるときは、**荷重、部材の性質、解析条件**の順に確認します。
原典の式と SEPIKA の仮定の区別は、[法令・規準との関係](fundamentals/reference/sources.md)を参照してください。

| 確認したいこと | 参照先 |
| --- | --- |
| どの単位で式を評価するか。記号は何を表すか | [計算根拠の読み方](fundamentals/index.md)、[単位系](fundamentals/reference/units.md)、[記号の扱い](fundamentals/reference/symbols.md) |
| 床荷重がどの梁に伝わるか。地震力にどの重量を使うか | [荷重・重量・質量](loads/index.md) |
| 強度・ヤング係数・密度をどう決めるか | [材料定数・強度](materials/index.md) |
| 断面寸法から面積や断面二次モーメントをどう求めるか | [断面形状別の算定](sections/index.md)、[断面諸量の基本](sections/elastic-properties.md) |
| 支点や接合条件が部材剛性にどう影響するか | [材料・断面諸量・弾性剛性](sections-and-stiffness/index.md) |
| ひび割れ・降伏・除荷後の挙動をどう表すか | [非線形モデル・復元力](nonlinear/index.md) |
| 応力・変形をどう解き、収束をどう判断するか | [構造解析の方法](analysis/index.md) |

画面で実行できる計算は[解析の実行手順](../guide/analysis/index.md)、応力から検定比を求める手順は[設計](../design/index.md)を参照してください。
