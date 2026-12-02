"""Smoke-test all four Exercise 4 editions from disk in Qt WebEngine."""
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
    print(f"Checking {filename} at width {view.width()}", flush=True)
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
        [...document.querySelectorAll('video[controls]')].every(video =>
          video.readyState >= 1 && !video.error && video.duration > 4)
    """), (filename, "video metadata")

    for i in (3, 4):
        assert evaluate(page, f"""
            (() => {{
              const figure = document.querySelector('#slide-{i} [data-skin-compare]');
              const [before, contact] = figure.querySelectorAll('img');
              const button = figure.querySelector('button');
              if (before.hidden || !contact.hidden) return false;
              button.click();
              if (!before.hidden || contact.hidden || !contact.naturalWidth) return false;
              button.click();
              return !before.hidden && contact.hidden;
            }})()
        """), (filename, i, "skin still comparison")

    assert evaluate(page, """
        (() => {
          const panel = document.querySelector('[data-lab=skin]');
          const [a, b] = panel.querySelectorAll('button');
          const output = panel.querySelector('output');
          const canvas = panel.querySelector('canvas');
          const initial = canvas.toDataURL();
          b.click();
          if (!output.textContent.includes('A 6 · B 3') ||
              !output.textContent.endsWith(' A') || canvas.toDataURL() === initial) {
            return false;
          }
          a.click();
          if (!output.textContent.includes('A 0 · B 3') || !output.textContent.endsWith(' B')) {
            return false;
          }
          b.click();
          return output.textContent.startsWith('A 0 · B 0');
        })()
    """), (filename, "skin lab")

    if filename.startswith("kids"):
        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=ball-drop]');
              const options = [...panel.querySelectorAll('[aria-pressed]')];
              const canvas = panel.querySelector('canvas');
              const drop = panel.querySelector('.drop-balls');
              const output = panel.querySelector('output');
              if (!drop.disabled || options.length !== 4) return false;
              const initial = canvas.toDataURL();
              options[2].click();
              if (drop.disabled || initial === canvas.toDataURL() || options[2].getAttribute('aria-pressed') !== 'true') {
                return false;
              }
              const ready = output.textContent;
              drop.click();
              return output.textContent !== ready;
            })()
        """), (filename, "animated ball drop")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=simulator-drop]');
              const options = [...panel.querySelectorAll('[aria-pressed]')];
              const drop = panel.querySelector('.drop-balls');
              const video = panel.querySelector('video');
              return options.length === 4 && drop.disabled && options.every((option, i) => {
                option.click();
                const path = '/drop-' + (i + 1);
                return !drop.disabled && video.paused && video.currentTime === 0 &&
                  video.poster.endsWith(path + '.jpg') &&
                  video.querySelector('source').src.endsWith(path + '.webm');
              });
            })()
        """), (filename, "simulator clip selection")

    if filename.startswith("index"):
        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=retreat]');
              const [left, right, leg] = panel.querySelectorAll('button');
              const output = panel.querySelector('output');
              left.click();
              right.click();
              leg.click();
              if (![left, right, leg].every(button => output.textContent.includes(button.textContent))) return false;
              left.click();
              return !output.textContent.includes(left.textContent) &&
                [right, leg].every(button => output.textContent.includes(button.textContent));
            })()
        """), (filename, "simultaneous retreat")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=arm-damped]');
              const angle = panel.querySelector('[name=angle]');
              const method = panel.querySelector('[name=method]');
              const lambda = panel.querySelector('[name=lambda]');
              const output = panel.querySelector('output');
              const rates = () => [...output.textContent.matchAll(/[0-9]+[.,][0-9]+/g)]
                .map(value => Number(value[0].replace(',', '.')));
              function set(field, value, event = 'input') {
                field.value = value;
                field.dispatchEvent(new Event(event, { bubbles: true }));
              }

              const [dampedRate, dampedError] = rates();
              set(lambda, 0.4);
              const [strongRate, strongError] = rates();
              set(method, 'pinv', 'change');
              const [pinvRate, pinvError] = rates();
              if (!(strongRate < dampedRate && strongError > dampedError &&
                    pinvRate > dampedRate && pinvError === 0 && lambda.disabled)) {
                return false;
              }

              set(angle, 0);
              const [straightRate, straightError] = rates();
              set(angle, 60);
              set(method, 'transpose', 'change');
              const [transposeRate, transposeError] = rates();
              return straightRate === 0 && straightError === 0.10 &&
                transposeRate > 0 && transposeError > 0;
            })()
        """), (filename, "Jacobian lab")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        for key in ("XDG_DATA_HOME", "XDG_CACHE_HOME", "XDG_CONFIG_HOME"):
            os.environ[key] = work
        app = QApplication([])
        view = QWebEngineView()
        view.show()
        for width, height in [(1366, 768), (390, 844)]:
            view.resize(width, height)
            for suffix in ("", "-cs"):
                check(view, f"index{suffix}.html", 18)
                check(view, f"kids{suffix}.html", 10)
        print("All four editions passed at desktop and mobile sizes.")
