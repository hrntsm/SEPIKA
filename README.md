# SEPIKA

Integrated Structural Analysis

<div align="center">
<img src="./assets/squid.png" width="25%" alt="SEPIKA ロゴ">
</div>

## 概要

SEPIKA（セピカ）は、Rust で開発する日本の建築構造計算一貫プログラムです。
モデル作成から荷重計算・構造解析・検定・設計・レポートまでを一つの流れで扱い、
計算根拠を確認しながら構造設計を進められるオープンソースのソフトウェアを目指しています。

## 開発状況・はじめ方

現在は開発中です。RC造・S造を対象に機能の実装・検証と GUI の整備を進めており、
一般利用向けの完成した正式リリースとして案内する段階ではありません。
開発参加やソースコードからの検証は [CONTRIBUTING.md](CONTRIBUTING.md) を参照してください。

Windows 版は MSVC、Windows SDK、DirectX 12 が使える環境で、リポジトリのルートから `cargo run --locked -p sepika-desktop` で起動します。[画面と基本操作](docs/guide/model/workspace/index.md)を参照してください。

## ドキュメント

利用方法・現在の対応範囲・制約・計算根拠は、
[利用者向けドキュメントサイト](https://hrntsm.github.io/SEPIKA/) を参照してください。

## 開発への参加

開発参加の手順は [CONTRIBUTING.md](CONTRIBUTING.md)、
設計判断・検証記録・アーキテクチャは [開発資料の索引](dev_docs/README.md) にまとめています。
未完了の開発作業・不具合報告・提案は [GitHub Issues](https://github.com/hrntsm/SEPIKA/issues) で扱います。
[V&V](dev_docs/v_and_v/README.md) は検証状態と証跡を管理します。

## ライセンス

[MIT License](LICENSE)。LAPACK 由来部分には[第三者ライセンス](crates/sepika-math/LICENSE-LAPACK)、計算書 PDF 用の BIZ UDPゴシックには [SIL Open Font License 1.1](crates/sepika-pdf/fonts/OFL.txt) が適用されます。バイナリの再配布時にも両方のライセンスを同梱してください。
