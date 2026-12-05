// mdBook のテンプレート（index.hbs）を丸ごと上書きすると mdBook の更新に追従できなくなるため、
// 追加スクリプトから DOM を組み立てる方式にしている。
(function () {
    "use strict";

    var main = document.querySelector("main");
    if (!main) {
        return;
    }

    var siteRoot = (typeof path_to_root === "string" ? path_to_root : "") + "../";
    var nav = document.createElement("nav");
    nav.className = "site-nav";
    nav.setAttribute("aria-label", "ドキュメント全体");
    var books = [["トップ", "index.html"], ["使い方", "guide/index.html"],
        ["解析理論", "theory/index.html"], ["設計", "design/index.html"]];
    books.forEach(function (item) {
        var link = document.createElement("a");
        link.textContent = item[0];
        link.href = siteRoot + item[1];
        nav.appendChild(link);
    });
    main.prepend(nav);

    var footer = document.createElement("footer");
    footer.className = "site-footer";

    var copyright = document.createElement("p");
    copyright.className = "site-footer-copyright";
    copyright.textContent = "© 2026 Hiroaki NATSUME";

    var notice = document.createElement("p");
    notice.className = "site-footer-notice";

    var licenseLink = document.createElement("a");
    licenseLink.href = "https://github.com/hrntsm/SEPIKA/blob/main/LICENSE";
    licenseLink.textContent = "MIT License";

    var disclaimerLink = document.createElement("a");
    disclaimerLink.href = siteRoot + "index.html#license";
    disclaimerLink.textContent = "ライセンスと免責事項";

    notice.appendChild(document.createTextNode("SEPIKA は "));
    notice.appendChild(licenseLink);
    notice.appendChild(
        document.createTextNode(
            " のもとで「現状のまま（AS IS）」提供するソフトウェアです。計算結果および本ドキュメントについて、いかなる保証も行いません（",
        ),
    );
    notice.appendChild(disclaimerLink);
    notice.appendChild(document.createTextNode("）。"));

    footer.appendChild(copyright);
    footer.appendChild(notice);
    main.appendChild(footer);
})();
