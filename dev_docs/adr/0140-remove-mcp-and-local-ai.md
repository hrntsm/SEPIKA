# MCP サーバと GUI の外部 AI 接続を廃止する

Status: partially superseded by ADR-0260（設計案比較） / ADR-0187（数量の根拠の保存）

[Issue #1740](https://github.com/hrntsm/SEPIKA/issues/1740) で、独立 MCP サーバと GUI への外部 AI 接続を廃止した。接続を無効化するだけでは、専用の通信、権限管理、再送・受理、保存形式を保守し続ける必要がある。通常の GUI 操作、解析・検定、OVIKA の共通処理は維持する。

この時点で残した数量の保存根拠は [ADR 0187](0187-remove-quantity-takeoff.md)、設計案の比較・採否は [ADR 0260](0260-single-project-model.md) で廃止した。
