// 시뮬레이션 상태를 어디서 받을지 정한다.
//
// 정적 사이트: 같은 폴더의 pkg/radar_web.js(WebAssembly)가 있으면 브라우저 안에서
// 시뮬레이션을 실제 시간에 맞춰 돌리고, 서버가 보내던 것과 같은 JSON을 돌려준다.
// 데스크톱 앱: pkg가 없으므로 Rust 서버에 요청한다.
// 탭 틀(index.html) 안의 화면은 직접 돌리지 않고 틀이 만든 공급원을 함께 쓴다. 그래서 화면을
// 오가도 시뮬레이션이 이어지고, 레이더 비교와 단일 레이더 화면이 같은 장면을 본다.
// 공급원은 JSON 글자를 돌려주고, 객체는 화면마다 자기 쪽에서 만든다(iframe 사이에서 객체를 넘기지 않는다).
const SEED = 2026;

function serverBackend() {
  document.documentElement.dataset.mode = "server";
  return { text: async (query) => (await fetch(query, { cache: "no-store" })).text() };
}

async function wasmBackend() {
  const wasm = await import("./pkg/radar_web.js");
  await wasm.default();
  const scenes = {};
  const scene = (name) =>
    (scenes[name] ??= name === "comparison" ? new wasm.Comparison(SEED)
      : name === "intercept" ? new wasm.Intercept(SEED) : new wasm.Multi(SEED));
  // 상태를 달라고 할 때마다 그 장면을 실제로 흐른 시간만큼 진행한다. 화면이 매 프레임 상태를
  // 받으면 시뮬레이션도 매 프레임 진행하므로 빔이 끊기지 않는다. 탭이 숨었다 돌아오면
  // Rust 쪽이 한 번에 0.5초까지만 진행한다.
  const lastAdvance = {};
  const advance = (name) => {
    const now = performance.now();
    const s = scene(name);
    if (name in lastAdvance) s.advance((now - lastAdvance[name]) / 1000);
    lastAdvance[name] = now;
    return s;
  };
  document.documentElement.dataset.mode = "wasm";
  return {
    text: async (query) => {
      const [route, rest = ""] = query.split("?");
      const p = new URLSearchParams(rest);
      const live = (name) => {
        const s = advance(name);
        if (p.has("speed")) s.set_speed(Number(p.get("speed")));
        if (p.has("restart")) s.restart();
        return s.state();
      };
      const text =
        route === "/state" ? advance("comparison").state(Number(p.get("sel")) || 0, p.get("filter") === "imm")
        : route === "/state-classic" ? advance("comparison").classic()
        : route === "/intercept-state" ? live("intercept")
        : route === "/multi-state" ? live("multi")
        : null;
      if (text === null) throw new Error("unknown route " + route);
      return text;
    },
  };
}

let shared = null;
try {
  if (window.parent !== window && window.parent.radarShell) shared = window.parent.radarShell;
} catch {}
let source;
if (shared) {
  source = await shared.backend;
  document.documentElement.dataset.mode = window.parent.document.documentElement.dataset.mode;
} else {
  try {
    source = await wasmBackend();
  } catch {
    source = serverBackend();
  }
  window.radarShell?.resolveBackend(source);
}
const backend = { get: async (query) => JSON.parse(await source.text(query)) };
window.dispatchEvent(new CustomEvent("radar-backend", { detail: backend }));
