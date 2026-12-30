# 開発・単位・保存・画面

| ADR | 現在も有効な判断と適用範囲 | 変更部分の判断 |
| --- | --- | --- |
| [0366](../0366-independent-implementation.md) | 他社製品との比較を受け付け、仕様の採用・検証の根拠を独立に確認する | — |
| [0351](../0351-story-links.md) | 階複製の建物節点と、基準階からの部材別・項目別連動 | — |
| [0343](../0343-new-ui-rendering.md) | 新UIのWindows向け描画構成とアプリケーションAPIの境界 | — |
| [0344](../0344-frame-topology.md) | 建物の入力材から解析用の節点と区間を再生成する | [0345](../0345-linear-frame-segments.md)、[0335](../0335-brace-pairs.md) |
| [0345](../0345-linear-frame-segments.md) | 元材での準備計算と区間ごとの線形静的応答 | [0346](../0346-segment-combinations.md) |
| [0346](../0346-segment-combinations.md) | 解析区間のケース別応答から長期・短期の応力図を表示する | [0347](../0347-girder-attachments.md) |
| [0347](../0347-girder-attachments.md) | 取付点で分割した大梁を元の一本として断面検定する | [0348](../0348-girder-moment-transfer.md) |
| [0348](../0348-girder-moment-transfer.md) | 大梁の取付点で局所三軸のモーメントを伝達する | — |
| [0330](../0330-girder-profiles.md) | 階・符号ごとに保持する大梁の端部断面長・ハンチ長 | [0331](../0331-girder-profile-analysis.md) |
| [0331](../0331-girder-profile-analysis.md) | 変断面大梁の区間別自重・中央断面剛性・一本の検定 | — |
| [0307](../0307-calculation-report.md) | 電子計算書の根拠・記載事項・章構成の分離、版の固定と PDF 組版 | — |
| [0302](../0302-diagnostic-report.md) | 診断の工程別集計と現在の診断・保存時の記録の区別 | — |
| [0301](../0301-diagnostic-codes.md) | 診断コードの発番元・担当の区別と番号の維持 | — |
| [0260](../0260-single-project-model.md) | 設計案比較を廃止し、プロジェクトごとに一つの編集モデルを扱う | — |
| [0257](../0257-crate-dependencies.md) | クレートの依存方向、GUI の編集・画面状態の所有、単一書き手とヘッドレス API | — |
| [0187](../0187-remove-quantity-takeoff.md) | 概算数量積算を廃止し、構造計算用の重量を維持する | — |
| [0178](../0178-member-analysis-method-from-preparation.md) | 部材表と解析モデルの3D表示は準備計算の方式判定を共有する | — |
| [0088](../0088-version-scoped-references.md) | 入力版内の対象照合と計算時入力による固定結果の参照。交換用識別・数量根拠・設計案比較は廃止 | [0141](../0141-remove-st-bridge.md)、[0187](../0187-remove-quantity-takeoff.md)、[0260](../0260-single-project-model.md) |
| [0081](../0081-load-responsibility-and-cmq.md) | 壁解析モデル生成をモデル層へ、梁CMQを実荷重応答へ集約する | — |
| [0059](../0059-incomplete-model-reference-integrity.md) | 入力完成度と保存可能な参照ID整合性の分離。分割大梁の要素参照を除く | [0184](../0184-single-element-frame-members.md) |
| [0014](../0014-schema-compatibility.md) | スキーマ互換は初回リリースまで維持しない | — |
| [0011](../0011-no-gpu-reserved-crates.md) | GPU は恒久的に実装せず、予約クレートを置かない | — |
| [0009](../0009-fail-loud-unassigned-inputs.md) | 未設定の材料・断面を既定値で埋めない | — |
| [0002](../0002-determinism.md) | 決定性は単一スレッドのビット一致を保証する | — |
| [0001](../0001-internal-units.md) | 内部単位系は N・mm・s。製品文書の式では規準の単位を使う | — |
