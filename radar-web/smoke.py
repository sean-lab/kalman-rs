"""웹앱 묶음을 헤드리스 Chrome으로 열어 네 화면이 실제로 도는지 확인한다.

사용: python3 radar-web/smoke.py http://127.0.0.1:8000 wasm
  두 번째 인자는 기대하는 상태 공급원이다. 정적 묶음은 wasm, 데스크톱 앱(Rust 서버)은 server.

화면마다 영어(기본), 한국어(?lang=ko), 일본어(?lang=ja)를 열고 다음을 확인한다.
- 스크립트 오류가 없다
- 상태 공급원이 기대한 것과 같다
- 시뮬레이션 시각이 흐른다 (헤더의 시각 칸이 두 번 읽었을 때 다르다)
- 영어 화면에는 한글·가나가 없고, 한국어 화면에는 한글이, 일본어 화면에는 가나가 있으며 한글은 없다
  (머리글의 언어 전환 링크는 빼고 본다)
- 머리글에 언어 전환 링크 세 개가 있다
- 화면 아래에 설명 카드가 있다
- 휴대폰·태블릿·데스크톱 크기에서 대시보드가 줄어들지 않고, 설명 카드가 그 아래에 오며, 가로로 넘치지 않는다
"""
import re
import sys

from playwright.sync_api import sync_playwright

base, expected_mode = sys.argv[1].rstrip("/"), sys.argv[2]
chrome = sys.argv[3] if len(sys.argv) > 3 else "/usr/bin/google-chrome"
PAGES = ["", "classic.html", "intercept.html", "multi.html"]
HANGUL = re.compile("[가-힣]")
KANA = re.compile("[぀-ヿ]")
VISIBLE_TEXT = """(() => {
  const sw = document.querySelector(".lang-switch");
  return document.body.innerText.replace(sw ? sw.innerText : "", "");
})()"""
LAYOUT = """(() => {
  const m = document.querySelector("main").getBoundingClientRect();
  const e = document.querySelector(".explain").getBoundingClientRect();
  return { main: Math.round(m.height), mainBottom: Math.round(m.bottom + scrollY),
           explainTop: Math.round(e.top + scrollY), scrollW: document.documentElement.scrollWidth };
})()"""
failures = []

with sync_playwright() as p:
    browser = p.chromium.launch(executable_path=chrome, args=["--no-sandbox"])
    for lang in ["en", "ko", "ja"]:
        for name in PAGES:
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(f"{base}/{name}" + ("" if lang == "en" else f"?lang={lang}"))
            page.wait_for_function("document.documentElement.dataset.mode !== undefined", timeout=30000)
            page.wait_for_timeout(2500)
            t1 = page.inner_text("#sTime")
            page.wait_for_timeout(2500)
            t2 = page.inner_text("#sTime")
            mode = page.evaluate("document.documentElement.dataset.mode")
            visible = page.evaluate(VISIBLE_TEXT)
            hangul = "".join(HANGUL.findall(visible)[:12])
            has_kana = bool(KANA.search(visible))
            problems = []
            if errors:
                problems.append(f"errors {errors[:2]}")
            if mode != expected_mode:
                problems.append(f"mode {mode}")
            if t1 == t2 or t2 in ("", "–"):
                problems.append(f"clock not moving ({t1!r} → {t2!r})")
            if lang != "ko" and hangul:
                problems.append(f"hangul on the {lang} page: {hangul}")
            if lang == "en" and has_kana:
                problems.append("kana on the English page")
            if lang == "ko" and not hangul:
                problems.append("no hangul on the Korean page")
            if lang == "ja" and not has_kana:
                problems.append("no kana on the Japanese page")
            if page.locator(".lang-switch a").count() != 3:
                problems.append("language switch missing")
            if page.locator(".explain .card").count() < 2:
                problems.append("explanation cards missing")
            # 창 크기를 바꿔도 대시보드가 줄어들지 않고 설명 카드가 그 아래에 오는지 (휴대폰, 태블릿, 데스크톱)
            for vw, vh in [(390, 844), (820, 1180), (1440, 900)]:
                page.set_viewport_size({"width": vw, "height": vh})
                page.wait_for_timeout(300)
                box = page.evaluate(LAYOUT)
                if box["main"] < 300 or box["explainTop"] < box["mainBottom"] - 1 or box["scrollW"] > vw:
                    problems.append(f"layout at {vw}x{vh}: {box}")
            print(f"{lang} {name or 'index.html'}: {'ok' if not problems else '; '.join(problems)} ({t1} → {t2})")
            failures += problems
            page.close()
    browser.close()

sys.exit(1 if failures else 0)
