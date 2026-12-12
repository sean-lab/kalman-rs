// 모든 화면이 함께 쓰는 도우미: 화면 언어, 시뮬레이션 상태 받기.
//
// - 화면 문구는 영어가 기본이고 `?lang=ko`면 한국어다. HTML에는 한국어를 쓰고 영어를
//   `data-en` 속성에 적어 두면, 영어 화면에서 그 속성으로 바꿔 넣는다.
// - 상태는 `radar("/state?…")`로 받는다. 정적 사이트에서는 sim.js가 WebAssembly로
//   시뮬레이션을 돌려 답하고, 데스크톱 앱에서는 Rust 서버에 그대로 요청한다.
"use strict";
const LANG = new URLSearchParams(location.search).get("lang") === "ko" ? "ko" : "en";
const L = (ko, en) => (LANG === "ko" ? ko : en);
document.documentElement.lang = LANG;
// 데스크톱 앱에만 있는 화면(3D 시네마틱)으로 가는 링크는 정적 사이트에서 숨긴다.
document.head.insertAdjacentHTML("beforeend", "<style>[data-mode=wasm] .desktop-only { display: none; }</style>");

window.radarBackend = new Promise((resolve) => {
  window.addEventListener("radar-backend", (e) => resolve(e.detail), { once: true });
});
async function radar(query) {
  return (await window.radarBackend).get(query);
}

document.addEventListener("DOMContentLoaded", () => {
  if (LANG === "en") {
    for (const el of document.querySelectorAll("[data-en]")) el.innerHTML = el.dataset.en;
    const title = document.querySelector("title[data-en]");
    if (title) document.title = title.dataset.en;
  } else {
    // 한국어 화면에서는 다른 화면으로 가는 링크도 한국어로 연다.
    for (const a of document.querySelectorAll("a[href]")) {
      const href = a.getAttribute("href");
      if (/^[a-z]+\.html$|^\.\/$/.test(href)) a.setAttribute("href", href + "?lang=ko");
    }
  }
});
