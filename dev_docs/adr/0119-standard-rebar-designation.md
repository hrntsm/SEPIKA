# RC梁・柱の標準異形鉄筋の呼び名と数値径を区別する

Status: partially superseded by ADR-0140（MCP通信） / ADR-0141（交換入力） / ADR-0183（SRCの配筋）、ADR-0273（RC梁の標準径の配置）、ADR-0276（RC柱の標準径の配置）

同じ数値19だけではD19と直径19 mmを区別できず、呼び名の数値から面積・周長を求めると静的ヒンジの要求せん断力やD10補強筋のせん断耐力を危険側に評価し得る。主筋・せん断補強筋の標準呼び名はメーカー寸法表の公称面積・周長を使い、最小あきや付着式で呼び名の数値を指定する項と主筋中心などの配置には呼び名の数値を使う。公称直径への一律置換は施工上の最外径を再現できず、有効せい・耐力・要求せん断力も同時に変えてしまう。

OVIKAのプロジェクトと計算時入力はMessagePackの文字列と数値で区別し、旧数値入力も数値径のまま保持する。公称面積は復元力・ヒンジ判定・ファイバー断面にも及ぶため、[ADR 0014](0014-schema-compatibility.md)に従い保存スキーマ版1のまま解析・検定の契約を更新した。[現行の配筋寸法と公称値](../../docs/design/allowable/01_02_鉄筋の許容応力度.md#配筋寸法と公称値)では、数値径でも丸鋼は対象外である。

関連 [#1584](https://github.com/hrntsm/SEPIKA/issues/1584) ・ [径区分 #961](https://github.com/hrntsm/SEPIKA/issues/961) ・ [数量 #1585](https://github.com/hrntsm/SEPIKA/issues/1585) ・ [取込計画の撤回 #1587](https://github.com/hrntsm/SEPIKA/issues/1587) ・ [MCP通信の廃止](0140-remove-mcp-and-local-ai.md) ・ [ST-Bridge入出力の廃止](0141-remove-st-bridge.md)
