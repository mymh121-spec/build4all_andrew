"""로컬 실습 페이지에서 비동기 작업과 파일 변환을 끝까지 기다린다."""
import os
from pathlib import Path
import shutil
import unittest

DOCS = Path(__file__).resolve().parents[1] / "docs"


def run_page(name, script, width=1240, query=""):
    from playwright.sync_api import sync_playwright

    edge = Path(os.environ.get("ProgramFiles(x86)", "")) / "Microsoft/Edge/Application/msedge.exe"
    browser = (os.environ.get("CHROME_BIN") or shutil.which("google-chrome") or
               shutil.which("chromium") or (str(edge) if edge.is_file() else None))
    if not browser:
        reason = "Chrome이나 Edge를 설치하고 필요하면 CHROME_BIN으로 실행 파일을 지정하세요."
        if os.environ.get("GITHUB_ACTIONS"):
            raise RuntimeError(reason)
        raise unittest.SkipTest(reason)
    with sync_playwright() as driver:
        with driver.chromium.launch(executable_path=browser, headless=True) as client:
            page = client.new_page(viewport={"width": width, "height": 850})
            page.goto((DOCS / name).as_uri() + query)
            return page.evaluate("""() => Promise.race([
                (async () => {""" + script + """})(),
                new Promise((_, reject) => setTimeout(
                    () => reject(Error("실습 처리가 60초 안에 끝나지 않았습니다.")), 60000))
            ])""")
