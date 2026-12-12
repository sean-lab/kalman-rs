// 시뮬레이션 상태를 어디서 받을지 정한다.
//
// 정적 사이트: 같은 폴더의 pkg/radar_web.js(WebAssembly)가 있으면 브라우저 안에서
// 시뮬레이션을 실제 시간에 맞춰 돌리고, 서버가 보내던 것과 같은 JSON을 돌려준다.
// 데스크톱 앱: pkg가 없으므로 Rust 서버에 요청한다.
const SEED = 2026;

function serverBackend() {
  document.documentElement.dataset.mode = "server";
  return { get: async (query) => (await fetch(query, { cache: "no-store" })).json() };
}

async function wasmBackend() {
  const wasm = await import("./pkg/radar_web.js");
  await wasm.default();
  const scenes = {};
  const scene = (name) =>
    (scenes[name] ??= name === "comparison" ? new wasm.Comparison(SEED)
      : name === "intercept" ? new wasm.Intercept(SEED) : new wasm.Multi(SEED));
  // 실제로 흐른 시간만큼 진행한다. 탭이 숨었다 돌아오면 Rust 쪽이 한 번에 0.5초까지만 진행한다.
  let last = performance.now();
  setInterval(() => {
    const now = performance.now(), dt = (now - last) / 1000;
    last = now;
    for (const s of Object.values(scenes)) s.advance(dt);
  }, 50);
  document.documentElement.dataset.mode = "wasm";
  return {
    get: async (query) => {
      const [route, rest = ""] = query.split("?");
      const p = new URLSearchParams(rest);
      const live = (name) => {
        const s = scene(name);
        if (p.has("speed")) s.set_speed(Number(p.get("speed")));
        if (p.has("restart")) s.restart();
        return s.state();
      };
      const text =
        route === "/state" ? scene("comparison").state(Number(p.get("sel")) || 0, p.get("filter") === "imm")
        : route === "/state-classic" ? scene("comparison").classic()
        : route === "/intercept-state" ? live("intercept")
        : route === "/multi-state" ? live("multi")
        : null;
      if (text === null) throw new Error("unknown route " + route);
      return JSON.parse(text);
    },
  };
}

let backend;
try {
  backend = await wasmBackend();
} catch {
  backend = serverBackend();
}
window.dispatchEvent(new CustomEvent("radar-backend", { detail: backend }));
