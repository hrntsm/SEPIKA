"use strict";
const tools = document.querySelector(".tools");
if (tools) {
    const [search, attention] = tools.querySelectorAll("input");
    const status = tools.querySelector("[role=status]");
    const blocks = Array.from(document.querySelectorAll(".block"));
    function filter() {
        const query = search.value.trim().toLowerCase();
        let count = 0;
        for (const block of blocks) {
            const rows = block.querySelectorAll("tbody tr");
            const heading = block.querySelector("h2").textContent.toLowerCase();
            let visible = false;
            for (const row of rows) {
                const match = !query || heading.includes(query) || row.id.toLowerCase().includes(query) ||
                    Array.from(row.cells).slice(0, -1).some(cell => cell.textContent.toLowerCase().includes(query));
                row.hidden = !match || (attention.checked && !row.classList.contains("attention"));
                if (!row.hidden) {
                    visible = true;
                    count++;
                }
            }
            block.hidden = (query !== "" || attention.checked) && !visible;
        }
        status.textContent = query || attention.checked ? count + " 行を表示" : "";
    }
    tools.hidden = false;
    tools.addEventListener("input", filter);
    function reveal() {
        const row = document.getElementById(location.hash.slice(1));
        if (!row) return;
        search.value = "";
        attention.checked = false;
        filter();
        row.scrollIntoView({block: "center"});
    }
    window.addEventListener("hashchange", reveal);
    window.addEventListener("pageshow", reveal);
}
