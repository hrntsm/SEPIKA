# 実装参照の読み方

[計算根拠の読み方](../index.md)の項目一覧

このセクションの各ページには、その説明に対応する実装箇所を示す `<div class="impl-ref">` の表示が入ります。中には、次のように関数・モジュール名とソースファイルを書きます。

```
**実装参照**：`sepika_xxx::module::item`（`crates/...`）が…します。
```

この表示は警告やエラーではありません。計算を実装しているコードへたどるための入口を示すものです。
行番号は、コードの変更で陳腐化するため書きません。コードを確認するときは、示された関数名やファイルパスをコード検索でたどってください。

このドキュメントは実装が依拠する根拠を説明するものであり、個々の建築物の設計における式の適用可否（適用範囲や前提条件）の判断は、設計者（構造設計一級建築士等）の責任に属します。

<details>
<summary>開発者向け: 設計判断・検証記録</summary>

- [設計判断・検証記録（dev_docs/）](https://github.com/hrntsm/SEPIKA/blob/main/dev_docs/README.md)：開発者向け文書の配置。出典の分類 A/B の根拠となる[原典照合リスト](https://github.com/hrntsm/SEPIKA/blob/main/dev_docs/v_and_v/原典照合リスト.md)は Verification & Validation として `dev_docs/v_and_v/` にあります。
- [検証記録（dev_docs/v_and_v/）](https://github.com/hrntsm/SEPIKA/blob/main/dev_docs/v_and_v/README.md)：各要素・各設計式の Verification & Validation レポート。
- 力学の閉形式（ティモシェンコ梁剛性、CMQ、Newmark 更新式など）は、理論解と一致するかどうかの数値 DoD で自己検証し、その記録を V&V に置いています。

</details>
