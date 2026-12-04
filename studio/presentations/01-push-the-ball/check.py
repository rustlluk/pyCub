"""Smoke-test the four local editions in Qt WebEngine with the Studio dependencies."""
import os
from pathlib import Path
import sys
import tempfile

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--disable-gpu")
os.environ.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")

from PySide6.QtCore import QEventLoop, Qt, QTimer, QUrl
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from PySide6.QtWebEngineCore import QWebEngineSettings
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


def load(view, filename):
    loop = QEventLoop()
    view.loadFinished.connect(loop.quit)
    view.load(QUrl.fromLocalFile(str(folder / filename)))
    QTimer.singleShot(10000, loop.quit)
    loop.exec()
    view.loadFinished.disconnect(loop.quit)


def check(view, filename, count):
    print(f"Checking {filename} at {view.width()} × {view.height()}", flush=True)
    load(view, filename)
    page = view.page()
    assert evaluate(page, "slides.length") == count
    for i in range(count):
        assert evaluate(page, f"""
            location.hash = 'slide-{i + 1}'; show();
            (() => {{
              const slide = document.querySelector('.slide:not([hidden])');
              return slide.id === 'slide-{i + 1}' &&
                [...slide.querySelectorAll('img')].every(img => img.naturalWidth > 0) &&
                document.documentElement.scrollWidth <= innerWidth + 1 &&
                (innerWidth < 1920 || document.documentElement.scrollHeight <= innerHeight + 1);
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
          if (questions.length !== (kids ? 9 : 16)) return false;
          for (const question of questions) {
            const summary = question.querySelector('summary');
            const answer = question.querySelector('p, ol');
            if (question.open || !answer?.textContent.trim()) return false;
            summary.click();
            if (!question.open) return false;
            summary.click();
            if (question.open) return false;
          }
          if (kids && document.querySelector('.slide > details.question ol')?.children.length !== 4) return false;
          if (!kids) {
            const inline = document.querySelector('article :not(pre) > code');
            const block = document.querySelector('pre > code');
            if (getComputedStyle(inline).backgroundColor === getComputedStyle(block).backgroundColor) return false;
            const construction = slides[2].querySelector('[data-lab=fk-triangles]');
            const toggle = construction.querySelector('button');
            const svg = construction.querySelector('svg');
            if (toggle.getAttribute('aria-pressed') !== 'false' || svg.querySelector('polygon')) return false;
            toggle.click();
            if (toggle.getAttribute('aria-pressed') !== 'true' || svg.querySelectorAll('polygon').length !== 2) return false;
            const componentLabels = [...svg.querySelectorAll('.fk-component')].map(label => label.textContent);
            if (componentLabels.join(' ') !== 'Δx₁ Δy₁ Δx₂ Δy₂') return false;
            const elbow = construction.querySelectorAll('input')[1];
            elbow.value = -90; elbow.dispatchEvent(new Event('input'));
            if (!svg.textContent.includes('q₁ + q₂ = −60°') ||
                !svg.textContent.includes(cs ? '(5,0; −8,7) cm' : '(5.0, −8.7) cm')) return false;
            toggle.click();
            if (toggle.getAttribute('aria-pressed') !== 'false' || svg.querySelector('polygon') || elbow.value !== '-90') return false;
            const inverse = slides[3].querySelector('[data-lab=ik-triangles]');
            const [, across, far, flip, triangles] = inverse.querySelectorAll('button');
            const inversePlot = inverse.querySelector('svg');
            if (triangles.getAttribute('aria-pressed') !== 'false' || inversePlot.querySelector('polygon')) return false;
            triangles.click();
            if (inversePlot.querySelectorAll('polygon').length !== 2 ||
                !inversePlot.textContent.includes('β = 45° · q₁ = α − β = 0°')) return false;
            const directions = [...inversePlot.querySelectorAll('text')].map(label => label.textContent);
            if (!directions.includes('α') || !directions.includes('β')) return false;
            flip.click();
            if (!inversePlot.textContent.includes('β = −45° · q₁ = α − β = 90°')) return false;
            far.click();
            if (!flip.disabled || inversePlot.querySelector('polygon')) return false;
            across.click();
            if (flip.disabled || inversePlot.querySelectorAll('polygon').length !== 2) return false;
            triangles.click();
            if (inversePlot.querySelector('polygon') || across.getAttribute('aria-pressed') !== 'true') return false;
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
          if (!ik.querySelector('svg').getAttribute('aria-label').includes(cs ? 'Loket −90°' : 'Elbow −90°')) return false;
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


def wait_for(page, script):
    for _ in range(100):
        if evaluate(page, script):
            return
        QTest.qWait(50)
    raise AssertionError(f"Timed out waiting for {script}")


def check_fullscreen_language(view):
    page = view.page()
    page.settings().setAttribute(QWebEngineSettings.WebAttribute.FullScreenSupportEnabled, True)
    page.fullScreenRequested.connect(lambda request: request.accept())
    for filename, translated in [
        ("index.html", "index-cs.html"),
        ("kids-cs.html", "kids.html"),
    ]:
        print(f"Checking fullscreen language switch from {filename}", flush=True)
        load(view, filename)
        wait_for(page, f"location.pathname.endsWith('/{filename}') && document.readyState === 'complete'")
        evaluate(page, "location.hash = 'slide-3'; show(); document.querySelector('#fullscreen').focus()")
        QTest.keyClick(view.focusProxy(), Qt.Key.Key_Return)
        wait_for(page, "document.fullscreenElement === document.documentElement")

        evaluate(page, "window.addEventListener('message', event => { window.deckLocation = event.data.href })")
        evaluate(page, "document.querySelector('.language').click()")
        wait_for(page, f"window.deckLocation?.endsWith('/{translated}#slide-3')")
        assert evaluate(page, "document.fullscreenElement === document.documentElement")

        evaluate(page, "void document.exitFullscreen()")
        wait_for(page, f"""
            location.href.endsWith('/{translated}#slide-3') && document.readyState === 'complete' &&
            !document.fullscreenElement &&
            document.querySelector('.slide:not([hidden])')?.id === 'slide-3'
        """)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        for key in ("XDG_DATA_HOME", "XDG_CACHE_HOME", "XDG_CONFIG_HOME"):
            os.environ[key] = work
        app = QApplication(sys.argv)
        for width, height in [(1920, 1080), (1920, 960), (1366, 768), (390, 844)]:
            view = QWebEngineView()
            view.show()
            view.resize(width, height)
            for suffix in ["", "-cs"]:
                check(view, f"index{suffix}.html", 15)
                check(view, f"kids{suffix}.html", 16)
        view.resize(1366, 768)
        check_fullscreen_language(view)
        print("All four editions passed at desktop and mobile sizes, including fullscreen language switching.")
