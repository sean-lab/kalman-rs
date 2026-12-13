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

// 네 화면은 index.html의 탭 틀 안에서 iframe으로 열린다. 화면 파일을 바로 열면 틀로 옮겨 간다
// (예전 주소 /intercept 등도 그대로 쓸 수 있게). 틀 안에서는 화면 사이 링크를 탭 전환으로 바꾼다.
const VIEW_OF = { compare: "compare", intercept: "intercept", multi: "multi", classic: "classic" };
const PAGE_VIEW = VIEW_OF[(location.pathname.split("/").pop() || "").replace(/\.html$/, "")] ?? null;
const SHELL = (() => {
  try { return window.parent !== window ? window.parent.radarShell ?? null : null; } catch { return null; }
})();
if (PAGE_VIEW && !SHELL) {
  const q = new URLSearchParams(location.search);
  q.delete("embed");
  if (PAGE_VIEW !== "compare") q.set("view", PAGE_VIEW);
  const s = q.toString();
  location.replace("./" + (s ? "?" + s : "") + location.hash);
}
if (SHELL) {
  document.documentElement.dataset.embed = "";
  // 틀이 이 화면을 숨기면 requestAnimationFrame과 setTimeout으로 도는 그리기·상태 받기를 붙잡아 두고,
  // 다시 보이면 풀어 준다. 시뮬레이션은 요청이 올 때만 진행하므로 숨은 동안 멈춰 있다.
  const raf = window.requestAnimationFrame.bind(window), timeout = window.setTimeout.bind(window);
  let paused = !SHELL.isShown?.(PAGE_VIEW), held = [];
  // 숨기기 전에 걸어 둔 콜백도 숨은 뒤에 불리면 붙잡는다(숨은 iframe은 크기가 0이라 그리면 안 된다).
  const frameCb = (cb) => (ts) => (paused ? held.push(() => raf(frameCb(cb))) : cb(ts));
  window.requestAnimationFrame = (cb) => (paused ? (held.push(() => raf(frameCb(cb))), 0) : raf(frameCb(cb)));
  window.setTimeout = (cb, ms, ...args) =>
    timeout(() => (paused ? held.push(() => cb(...args)) : cb(...args)), ms);
  window.radarPause = (on) => {
    paused = on;
    if (!on) { const h = held; held = []; for (const f of h) f(); }
  };
}
// 데스크톱 앱에만 있는 화면(3D 시네마틱)으로 가는 링크는 정적 사이트에서 숨긴다.
document.head.insertAdjacentHTML(
  "beforeend",
  "<style>[data-mode=wasm] .desktop-only { display: none; }" +
    "[data-embed] header h1, [data-embed] header .view-link { display: none; }" +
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
  // 다른 화면으로 가는 링크도 지금 언어로 연다. 틀 안에서는 머리글의 화면 링크를 숨기고(탭이 대신한다),
  // 본문의 화면 링크는 누르면 탭을 바꾼다.
  for (const a of document.querySelectorAll("a[href]")) {
    const href = a.getAttribute("href");
    if (!/^[a-z]+\.html$|^\.\/$/.test(href)) continue;
    a.setAttribute("href", withLang(href, LANG));
    if (SHELL && a.closest("header")) a.classList.add("view-link");
  }
  if (SHELL) {
    document.addEventListener("click", (e) => {
      const a = e.target.closest?.("a[href]");
      const m = a && /^(?:\.\/|([a-z]+)\.html)(?:\?|$)/.exec(a.getAttribute("href"));
      if (!m || e.metaKey || e.ctrlKey || e.shiftKey) return;
      e.preventDefault();
      SHELL.show(VIEW_OF[m[1]] ?? "compare");
    });
    return;
  }
  // 머리글 오른쪽 끝에 언어 전환. 누르는 순간의 주소(틀이라면 지금 탭)를 그 언어로 다시 연다.
  const header = document.querySelector("header");
  if (header) {
    const links = Object.entries(LANGS)
      .map(([code, [short, name]]) =>
        `<a href="${withLang("./", code)}" data-lang="${code}" hreflang="${code}" lang="${code}" title="${name}"${code === LANG ? ' aria-current="true"' : ""}>${short}</a>`)
      .join("");
    header.insertAdjacentHTML("beforeend", `<nav class="lang-switch" aria-label="Language">${links}</nav>`);
    header.querySelector(".lang-switch").addEventListener("click", (e) => {
      const a = e.target.closest("a[data-lang]");
      if (!a) return;
      const q = new URLSearchParams(location.search);
      if (a.dataset.lang === "en") q.delete("lang"); else q.set("lang", a.dataset.lang);
      const s = q.toString();
      a.href = location.pathname + (s ? "?" + s : "");
    });
  }
});
