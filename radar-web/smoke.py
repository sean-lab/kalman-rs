"""웹앱 묶음을 헤드리스 Chrome으로 열어 네 화면이 실제로 도는지 확인한다.

네 화면은 index.html(탭 틀) 안의 iframe으로 열린다. 화면 하나를 볼 때는 `?view=<화면>`으로 틀을 열고
그 화면의 iframe 안을 본다.

사용: python3 radar-web/smoke.py http://127.0.0.1:8000 wasm
  두 번째 인자는 기대하는 상태 공급원이다. 정적 묶음은 wasm, 데스크톱 앱(Rust 서버)은 server.

화면마다 영어(기본), 한국어(?lang=ko), 일본어(?lang=ja)를 열고 다음을 확인한다.
- 스크립트 오류가 없다
- 상태 공급원이 기대한 것과 같다
- 시뮬레이션 시각이 흐른다 (헤더의 시각 칸이 두 번 읽었을 때 다르다)
- 영어 화면에는 한글·가나가 없고, 한국어 화면에는 한글이, 일본어 화면에는 가나가 있으며 한글은 없다
  (머리글의 언어 전환 링크는 빼고 본다)
- 틀의 머리글에 탭 네 개와 언어 전환 링크 세 개가 있고, 지금 화면의 탭이 선택되어 있다
- 화면 아래에 설명 카드가 있다
- 휴대폰·태블릿·데스크톱 크기에서 대시보드가 줄어들지 않고, 설명 카드가 그 아래에 오며, 가로로 넘치지 않는다

끝으로 탭 전환을 확인한다: 예전 주소(intercept.html)가 틀로 옮겨 가는지, 탭을 누르면 주소와 선택이
바뀌는지, 정적 묶음(wasm)에서는 숨은 화면의 시계가 멈추는지, 레이더 비교와 단일 레이더가 같은
시뮬레이션을 보는지(시각이 같은지).
"""
import re
import sys

from playwright.sync_api import sync_playwright

base, expected_mode = sys.argv[1].rstrip("/"), sys.argv[2]
chrome = sys.argv[3] if len(sys.argv) > 3 else "/usr/bin/google-chrome"
VIEWS = ["compare", "classic", "intercept", "multi"]
HANGUL = re.compile("[가-힣]")
KANA = re.compile("[぀-ヿ]")
VISIBLE_TEXT = """(() => document.body.innerText)()"""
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
        for name in VIEWS:
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(f"{base}/?view={name}" + ("" if lang == "en" else f"&lang={lang}"))
            page.wait_for_function("document.documentElement.dataset.mode !== undefined", timeout=30000)
            page.wait_for_selector(f"#view-{name}")
            frame = page.frame_locator(f"#view-{name}")
            doc = page.frame(url=lambda u: f"{name}.html" in u)
            doc.wait_for_function("document.documentElement.dataset.mode !== undefined", timeout=30000)
            page.wait_for_timeout(2500)
            t1 = frame.locator("#sTime").inner_text()
            page.wait_for_timeout(2500)
            t2 = frame.locator("#sTime").inner_text()
            mode = doc.evaluate("document.documentElement.dataset.mode")
            visible = doc.evaluate(VISIBLE_TEXT) + page.evaluate("document.querySelector('.tabs').innerText")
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
            if page.locator(".tab").count() != 4 or page.get_attribute(f"#tab-{name}", "aria-selected") != "true":
                problems.append("tabs missing or wrong tab selected")
            if frame.locator(".lang-switch, header h1").filter(visible=True).count():
                problems.append("embedded view shows its own logo or language switch")
            if frame.locator(".explain .card").count() < 2:
                problems.append("explanation cards missing")
            # 창 크기를 바꿔도 대시보드가 줄어들지 않고 설명 카드가 그 아래에 오는지 (휴대폰, 태블릿, 데스크톱)
            for vw, vh in [(390, 844), (820, 1180), (1440, 900)]:
                page.set_viewport_size({"width": vw, "height": vh})
                page.wait_for_timeout(300)
                box = doc.evaluate(LAYOUT)
                shell_w = page.evaluate("document.documentElement.scrollWidth")
                if box["main"] < 300 or box["explainTop"] < box["mainBottom"] - 1 or box["scrollW"] > vw or shell_w > vw:
                    problems.append(f"layout at {vw}x{vh}: {box}, shell {shell_w}")
            print(f"{lang} {name}: {'ok' if not problems else '; '.join(problems)} ({t1} → {t2})")
            failures += problems
            page.close()

    # 탭 전환
    page = browser.new_page(viewport={"width": 1440, "height": 900})
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto(f"{base}/intercept.html?lang=ko")
    page.wait_for_url(lambda u: "view=intercept" in u, timeout=15000)
    page.wait_for_selector("#view-intercept")
    page.wait_for_timeout(3000)
    clock = lambda v: page.frame_locator(f"#view-{v}").locator("#sTime").inner_text()
    problems = []
    page.click("#tab-compare")
    page.wait_for_timeout(1500)
    if "view=" in page.url or page.get_attribute("#tab-compare", "aria-selected") != "true":
        problems.append(f"switch to compare: url {page.url}")
    hidden1 = clock("intercept")
    page.wait_for_timeout(2500)
    hidden2 = clock("intercept")
    if expected_mode == "wasm" and hidden1 != hidden2:
        problems.append(f"hidden view kept running ({hidden1} → {hidden2})")
    page.click("#tab-classic")
    page.wait_for_timeout(2500)
    page.click("#tab-compare")
    page.wait_for_timeout(1500)
    shared = (clock("compare"), clock("classic"))
    if abs(int(shared[0][-2:]) - int(shared[1][-2:])) % 60 > 2:
        problems.append(f"comparison and classic clocks differ {shared}")
    page.click("#tab-intercept")
    page.wait_for_timeout(1500)
    if clock("intercept") == hidden2 or "view=intercept" not in page.url:
        problems.append("intercept did not resume")
    if errors:
        problems.append(f"errors {errors[:2]}")
    print(f"tabs: {'ok' if not problems else '; '.join(problems)} (hidden {hidden1} → {hidden2}, shared {shared})")
    failures += problems
    browser.close()

sys.exit(1 if failures else 0)
