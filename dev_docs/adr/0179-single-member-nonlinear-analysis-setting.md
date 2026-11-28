# 柱・大梁の非線形解析方式は部材の一つの設定で指定する

Status: accepted

Related: [Issue #2043](https://github.com/hrntsm/SEPIKA/issues/2043)

公開要素種別 `ElementKind::Fiber` は基盤実装で導入され（[d89b813aa](https://github.com/hrntsm/SEPIKA/commit/d89b813aa251d402299cc68486070028b2915022)）、剛床を使う方式の自動判定は後から追加された（[17c25c5fb](https://github.com/hrntsm/SEPIKA/commit/17c25c5fbd512e5baca5162b2d27ca5ba54b4c1b)）。変更前は、方式設定で材端集中ばねを指定しても、要素種別が `Fiber` ならファイバーが使われる。この上書きは #2043 が禁じる暗黙の方式切替に当たる。

通常の柱・大梁では、[梁要素の非線形解析のモデル化](../../CONTEXT.md#解析)を部材ごとの一つの設定で指定し、ファイバーか材端集中ばねを選ぶ。専用の公開要素種別 `ElementKind::Fiber` は廃止するが、[ADR 0176](0176-remove-explicit-multi-spring.md) のマルチスプリングとは異なり、解析内部のファイバーモデルは残す。準備計算・解析・表示で方式と適用可否の判定を共有する [ADR 0178](0178-member-analysis-method-from-preparation.md) の方針は維持する。

旧要素種別を残して方式設定との矛盾を拒否する案なら、矛盾のない旧入力は引き続き使えるが、要素種別でも方式を指定する経路が残る。互換性を失っても、部材の種別・用途と方式を分け、指定元を一つにして優先順位を不要にする。

旧要素種別固有の線形評価は引き継がない。非線形解析方式にかかわらず、柱の上階SLから層側への切断力と区間の確認は [ADR 0133](0133-column-horizontal-force-section.md)・[0134](0134-story-column-paths-for-rigidity.md)・[0137](0137-column-axial-force-gravity-center.md) に従う。

新規の公開入力で方式指定自体を省略した場合はファイバーとする。旧要素種別 `Fiber` や旧方式の「自動」など、廃止した指定が明記された入力は省略とみなさず拒否する。[ADR 0014](0014-schema-compatibility.md) に従い、旧指定を別の要素種別や方式へ読み替えず、移行処理も設けない。
