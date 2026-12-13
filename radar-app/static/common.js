// 모든 화면이 함께 쓰는 도우미: 화면 언어, 시뮬레이션 상태 받기.
//
// - 화면 언어는 영어(기본), 한국어(`?lang=ko`), 일본어(`?lang=ja`)다. HTML에는 한국어를 쓰고
//   영어와 일본어를 `data-en`, `data-ja` 속성에 적어 두면 그 언어 화면에서 바꿔 넣는다.
//   스크립트 안의 문구는 `L(한국어, 영어, 일본어)`로 고른다.
// - 상태는 `radar("/state?…")`로 받는다. 정적 사이트에서는 sim.js가 WebAssembly로
//   시뮬레이션을 돌려 답하고, 데스크톱 앱에서는 Rust 서버에 그대로 요청한다.
"use strict";
// 머리글이 좁아 줄바꿈되지 않도록 짧은 코드로 보이고, 전체 이름은 툴팁으로 준다.
const LANGS = { en: ["EN", "English"], ko: ["KO", "한국어"], ja: ["JA", "日本語"] };
const LANG = (() => {
  const q = new URLSearchParams(location.search).get("lang");
  return q in LANGS ? q : "en";
})();
const L = (ko, en, ja) => (LANG === "ko" ? ko : LANG === "ja" ? (ja ?? en) : en);
document.documentElement.lang = LANG;
// 데스크톱 앱에만 있는 화면(3D 시네마틱)으로 가는 링크는 정적 사이트에서 숨긴다.
document.head.insertAdjacentHTML(
  "beforeend",
  "<style>[data-mode=wasm] .desktop-only { display: none; }" +
    ".lang-switch { margin-left: auto; display: flex; gap: 2px; font-size: 11px; }" +
    ".nav + .lang-switch { margin-left: 4px; }" +
    ".lang-switch a { color: inherit; opacity: .55; text-decoration: none; padding: 2px 6px; border-radius: 4px; }" +
    ".lang-switch a[aria-current] { opacity: 1; outline: 1px solid currentColor; }</style>",
);

window.radarBackend = new Promise((resolve) => {
  window.addEventListener("radar-backend", (e) => resolve(e.detail), { once: true });
});
async function radar(query) {
  return (await window.radarBackend).get(query);
}

// 같은 화면을 다른 언어로 여는 주소
function withLang(href, lang) {
  return lang === "en" ? href : href + "?lang=" + lang;
}

document.addEventListener("DOMContentLoaded", () => {
  if (LANG !== "ko") {
    const key = LANG === "ja" ? "ja" : "en";
    for (const el of document.querySelectorAll("[data-en]")) el.innerHTML = el.dataset[key] ?? el.dataset.en;
    const title = document.querySelector("title[data-en]");
    if (title) document.title = title.dataset[key] ?? title.dataset.en;
  }
  // 다른 화면으로 가는 링크도 지금 언어로 연다.
  for (const a of document.querySelectorAll("a[href]")) {
    const href = a.getAttribute("href");
    if (/^[a-z]+\.html$|^\.\/$/.test(href)) a.setAttribute("href", withLang(href, LANG));
  }
  // 머리글 오른쪽 끝에 언어 전환
  const header = document.querySelector("header");
  if (header) {
    const page = location.pathname.split("/").pop() || "./";
    const links = Object.entries(LANGS)
      .map(([code, [short, name]]) =>
        `<a href="${withLang(page, code)}" hreflang="${code}" lang="${code}" title="${name}"${code === LANG ? ' aria-current="true"' : ""}>${short}</a>`)
      .join("");
    header.insertAdjacentHTML("beforeend", `<nav class="lang-switch" aria-label="Language">${links}</nav>`);
  }
});
