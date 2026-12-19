# 立体線形時刻歴の途中保存・再開を廃止し、全区間の完了結果を保存する

Status: accepted

Related: [#2077](https://github.com/hrntsm/SEPIKA/issues/2077)、[#2061](https://github.com/hrntsm/SEPIKA/issues/2061)、[全区間の応答・再読込・旧途中状態の拒否の検証](../v_and_v/立体線形時刻歴_Issue2077_検証.md)

[旧 ADR 0103](https://github.com/hrntsm/SEPIKA/blob/6c7fff1fc8b12ecd9b78f021e2b5e3f5ae8bbb71/dev_docs/adr/0103-linear-timehistory-restart.md) を置き換え、立体線形時刻歴の途中保存・再開をGUI・ジョブ・公開ソルバーから廃止する。再開を残すには、保存した計算条件の照合と、分割した履歴・最大応答を全区間の結果として再構成する契約が必要になる。立体非線形・質点系と同じ全区間実行にそろえ、完了結果と途中状態を取り違える入口をなくす。

旧 `.sepika-th` を識別する専用診断や変換は残さない。通常のプロジェクト形式として読めなければ既存の形式エラーで拒否し、元のプロジェクトと波形から全区間を再実行する方法を製品文書で案内する。全区間実行の積分・減衰・記録の仕様と、OVIKAに保存する完了結果の形式・計算契約は変えない。
