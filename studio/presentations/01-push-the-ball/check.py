"""Smoke-test the four local editions in Qt WebEngine with the Studio dependencies."""
import os
from pathlib import Path
import sys
import tempfile

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--disable-gpu")
os.environ.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")

from PySide6.QtCore import QEventLoop, QTimer, QUrl
from PySide6.QtWidgets import QApplication
from PySide6.QtWebEngineWidgets import QWebEngineView

folder = Path(__file__).resolve().parent


def evaluate(page, script):
    loop = QEventLoop()
    result = []
    page.runJavaScript(script, 0, lambda value: (result.append(value), loop.quit()))
    QTimer.singleShot(5000, loop.quit)
    loop.exec()
    assert result, "Timed out evaluating slide"
    return result[0]


def check(view, filename, count):
    print(f"Checking {filename} at width {view.width()}", flush=True)
    loop = QEventLoop()
    view.loadFinished.connect(loop.quit)
    view.load(QUrl.fromLocalFile(str(folder / filename)))
    QTimer.singleShot(10000, loop.quit)
    loop.exec()
    view.loadFinished.disconnect(loop.quit)
    page = view.page()
    assert evaluate(page, "slides.length") == count
    for i in range(count):
        assert evaluate(page, f"""
            location.hash = 'slide-{i + 1}'; show();
            (() => {{
              const slide = document.querySelector('.slide:not([hidden])');
              return slide.id === 'slide-{i + 1}' &&
                [...slide.querySelectorAll('img')].every(img => img.naturalWidth > 0) &&
                document.documentElement.scrollWidth <= innerWidth + 1;
            }})()
        """), (filename, i + 1)
    assert evaluate(page, """
        (() => {
          const cs = document.documentElement.lang === 'cs';
          const kids = document.body.classList.contains('kids');
          if (!document.querySelector('.language').href.endsWith(location.hash)) return false;
          if (!document.querySelector('video').canPlayType('video/mp4')) return false;
          if (!document.querySelector('.counter').textContent.startsWith(cs ? 'Snímek' : 'Slide')) return false;
          const questions = [...document.querySelectorAll('details.question')];
          if (questions.length !== (kids ? 9 : 13)) return false;
          for (const question of questions) {
            const summary = question.querySelector('summary');
            const answer = question.querySelector('p, ol');
            if (question.open || !answer?.textContent.trim()) return false;
            summary.click();
            if (!question.open) return false;
            summary.click();
            if (question.open) return false;
          }
          if (kids && slides.at(-1).querySelector('details.question ol')?.children.length !== 4) return false;
          if (!kids) {
            const inline = document.querySelector('article :not(pre) > code');
            const block = document.querySelector('pre > code');
            if (getComputedStyle(inline).backgroundColor === getComputedStyle(block).backgroundColor) return false;
          }
          const jog = document.querySelector("[data-lab=jog]");
          if (jog) {
            const [bend, straighten] = jog.querySelectorAll("button");
            bend.click(); bend.click(); straighten.click();
            const step = jog.querySelector("select");
            step.value = 5; step.dispatchEvent(new Event("change")); bend.click();
            if (!jog.querySelector("output").textContent.includes(cs ? "Přímo v kroužku" : "In the ring")) return false;
          }
          const fk = document.querySelector('[data-lab=fk]');
          const elbow = fk.querySelectorAll('input')[1];
          elbow.value = 0; elbow.dispatchEvent(new Event('input'));
          if (!fk.querySelector('output').textContent.includes(cs ? '(20,0; 0,0)' : '(20.0, 0.0)')) return false;
          const ik = document.querySelector('[data-lab=ik]');
          const buttons = ik.querySelectorAll('button');
          buttons[3].click();
          if (!ik.querySelector('svg').getAttribute('aria-label').includes(cs ? 'Loket -90°' : 'Elbow -90°')) return false;
          buttons[2].click();
          if (!buttons[3].disabled) return false;
          const ctrl = document.querySelector('[data-lab=control]');
          ctrl.querySelector('button').click();
          if (!ctrl.querySelector('output').textContent.includes(cs ? '30,0°' : '30.0°')) return false;
          const push = document.querySelector('[data-lab=push]');
          const aim = push.querySelector('select');
          const trial = push.querySelector('button');
          const outcome = push.querySelector('output');
          trial.click();
          if (!outcome.textContent.includes(cs ? 'zůstal na stole' : 'Still on the table')) return false;
          aim.value = '2';
          aim.dispatchEvent(new Event('input', {bubbles: true}));
          trial.click();
          return outcome.textContent.includes(cs ? 'přejel přes okraj' : 'Over the edge');
        })()
    """), filename


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        for key in ("XDG_DATA_HOME", "XDG_CACHE_HOME", "XDG_CONFIG_HOME"):
            os.environ[key] = work
        app = QApplication(sys.argv)
        view = QWebEngineView()
        view.show()
        for width, height in [(1366, 768), (390, 844)]:
            view.resize(width, height)
            for suffix in ["", "-cs"]:
                check(view, f"index{suffix}.html", 15)
                check(view, f"kids{suffix}.html", 16)
        print("All four editions passed at desktop and mobile sizes.")
