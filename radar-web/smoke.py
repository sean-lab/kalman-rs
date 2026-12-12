"""웹앱 묶음을 헤드리스 Chrome으로 열어 네 화면이 실제로 도는지 확인한다.

사용: python3 radar-web/smoke.py http://127.0.0.1:8000 wasm
  두 번째 인자는 기대하는 상태 공급원이다. 정적 묶음은 wasm, 데스크톱 앱(Rust 서버)은 server.

화면마다 영어(기본)와 한국어(?lang=ko)를 열고 다음을 확인한다.
- 스크립트 오류가 없다
- 상태 공급원이 기대한 것과 같다
- 시뮬레이션 시각이 흐른다 (헤더의 시각 칸이 두 번 읽었을 때 다르다)
- 영어 화면에는 한글이 보이지 않고, 한국어 화면에는 한글이 보인다
"""
import re
import sys

from playwright.sync_api import sync_playwright

base, expected_mode = sys.argv[1].rstrip("/"), sys.argv[2]
chrome = sys.argv[3] if len(sys.argv) > 3 else "/usr/bin/google-chrome"
PAGES = ["", "classic.html", "intercept.html", "multi.html"]
HANGUL = re.compile("[가-힣]")
failures = []

with sync_playwright() as p:
    browser = p.chromium.launch(executable_path=chrome, args=["--no-sandbox"])
    for lang in ["en", "ko"]:
        for name in PAGES:
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            url = f"{base}/{name}" + ("?lang=ko" if lang == "ko" else "")
            page.goto(url)
            page.wait_for_function("document.documentElement.dataset.mode !== undefined", timeout=30000)
            page.wait_for_timeout(2500)
            t1 = page.inner_text("#sTime")
            page.wait_for_timeout(2500)
            t2 = page.inner_text("#sTime")
            mode = page.evaluate("document.documentElement.dataset.mode")
            visible = page.inner_text("body")
            has_hangul = bool(HANGUL.search(visible))
            problems = []
            if errors:
                problems.append(f"errors {errors[:2]}")
            if mode != expected_mode:
                problems.append(f"mode {mode}")
            if t1 == t2 or t2 in ("", "–"):
                problems.append(f"clock not moving ({t1!r} → {t2!r})")
            if lang == "en" and has_hangul:
                problems.append("hangul on the English page: " + HANGUL.findall(visible)[0])
            if lang == "ko" and not has_hangul:
                problems.append("no hangul on the Korean page")
            print(f"{lang} {name or 'index.html'}: {'ok' if not problems else '; '.join(problems)} ({t1} → {t2})")
            failures += problems
            page.close()
    browser.close()

sys.exit(1 if failures else 0)
