"""Smoke-test all four Exercise 3 editions from disk in Qt WebEngine."""
import os
from pathlib import Path
import tempfile

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--disable-gpu")
os.environ.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")

from PySide6.QtCore import QEventLoop, QTimer, QUrl
from PySide6.QtWidgets import QApplication
from PySide6.QtWebEngineWidgets import QWebEngineView

FOLDER = Path(__file__).resolve().parent


def evaluate(page, script):
    loop = QEventLoop()
    result = []
    page.runJavaScript(script, 0, lambda value: (result.append(value), loop.quit()))
    QTimer.singleShot(5000, loop.quit)
    loop.exec()
    assert result, "Timed out evaluating slide"
    return result[0]


def check(view, filename, count):
    print(f"Checking {filename} at {view.width()} × {view.height()}", flush=True)
    loop = QEventLoop()
    loaded = []
    def finish(ok):
        loaded.append(ok)
        loop.quit()

    view.loadFinished.connect(finish)
    view.load(QUrl.fromLocalFile(str(FOLDER / filename)))
    QTimer.singleShot(10000, loop.quit)
    loop.exec()
    view.loadFinished.disconnect(finish)
    assert loaded == [True], filename
    page = view.page()

    assert evaluate(page, "slides.length") == count
    for i in range(1, count + 1):
        assert evaluate(page, f"""
            show();
            (() => {{
              const slide = document.querySelector('.slide:not([hidden])');
              return slide.id === 'slide-{i}' &&
                document.querySelector('.language').hash === '#slide-{i}' &&
                [...document.querySelectorAll('header img, .slide:not([hidden]) img')]
                  .every(img => img.naturalWidth > 0) &&
                document.documentElement.scrollWidth <= innerWidth + 1 &&
                (innerWidth < 761 || document.documentElement.scrollHeight <= innerHeight + 1);
            }})()
        """), (filename, i)
        if i < count:
            assert evaluate(page, """
                document.body.dispatchEvent(new KeyboardEvent('keydown', {
                  key: 'ArrowRight', bubbles: true
                }));
                location.hash;
            """) == f"#slide-{i + 1}"

    assert evaluate(page, """
        (() => {
          const video = document.querySelector('video');
          if (video.readyState < 1 || video.error || video.duration < 1) return false;

          const panel = document.querySelector('[data-lab=aim]');
          const canvas = panel.querySelector('canvas');
          const initial = canvas.toDataURL();
          const ball = panel.querySelector('[name=ball]');
          const head = panel.querySelector('[name=head]');
          const output = panel.querySelector('output');
          function set(field, angle) {
            field.value = angle;
            field.dispatchEvent(new Event('input', { bubbles: true }));
            return output.textContent;
          }
          set(ball, 20);
          const right = set(head, 10);
          const left = set(head, 30);
          const aligned = set(head, 20);
          if (canvas.toDataURL() === initial) return false;

          const cs = document.documentElement.lang === 'cs';
          const camera = document.querySelector('[data-lab=camera]');
          const cameraOutput = camera.querySelector('output');
          const correct = camera.querySelector('button');
          if (!cameraOutput.textContent.endsWith(cs ? 'Míček v záběru' : 'Ball in view')) return false;
          set(camera.querySelector('[name=ball]'), 28);
          if (!cameraOutput.textContent.endsWith(cs ? 'Míček mimo záběr' : 'Ball out of view')) return false;
          correct.click();
          if (!cameraOutput.textContent.endsWith(cs ? 'Míček v záběru' : 'Ball in view') ||
              camera.querySelector('[name=head]').valueAsNumber !== 10) return false;
          if (document.body.classList.contains('kids')) {
            return right === (cs ? 'Otoč hlavu doprava.' : 'Turn the head right.') &&
              left === (cs ? 'Otoč hlavu doleva.' : 'Turn the head left.') &&
              aligned === (cs ? 'iCub se dívá na míček!' : 'iCub is looking at the ball!');
          }
          const angle = cs ? 'Úhel mezi paprsky' : 'Opening angle';
          return right.startsWith(angle + ' 10°') && right.endsWith('+10°') &&
            left.startsWith(angle + ' 10°') && left.endsWith('−10°') &&
            aligned.startsWith(angle + ' 0°');
        })()
    """), filename


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        for key in ("XDG_DATA_HOME", "XDG_CACHE_HOME", "XDG_CONFIG_HOME"):
            os.environ[key] = work
        app = QApplication([])
        for width, height in [(1920, 1080), (1920, 960), (1366, 768), (390, 844)]:
            view = QWebEngineView()
            view.show()
            view.resize(width, height)
            for suffix in ("", "-cs"):
                check(view, f"index{suffix}.html", 8)
                check(view, f"kids{suffix}.html", 6)
        print("All four editions passed at desktop and mobile sizes.")
