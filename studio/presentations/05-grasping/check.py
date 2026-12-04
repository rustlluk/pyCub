"""Smoke-test all four Exercise 5 editions from disk in Qt WebEngine."""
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
        [...document.querySelectorAll('video')].every(video =>
          video.readyState >= 1 && !video.error && video.duration > 6 && video.duration < 7)
    """), (filename, "video metadata")

    assert evaluate(page, """
        (() => {
          const cs = document.documentElement.lang === 'cs';
          function set(panel, name, value) {
            const field = panel.querySelector(`[name=${name}]`);
            field.value = value;
            field.dispatchEvent(new Event('input', { bubbles: true }));
            return panel.querySelector('output').textContent;
          }
          const friction = document.querySelector('[data-lab=friction]');
          const canvas = friction.querySelector('canvas');
          const initial = canvas.toDataURL();
          if (!set(friction, 'mu', 0.25).endsWith(cs ? 'Proklouzne' : 'Would slip') ||
              !set(friction, 'normal', 2).endsWith(cs ? 'Drží' : 'Holds') ||
              canvas.toDataURL() === initial) {
            return false;
          }

          if (document.body.classList.contains('kids')) {
            const pickup = document.querySelector('[data-lab=pickup]');
            const grip = pickup.querySelector('button');
            grip.click();
            if (!set(pickup, 'lift', 5).endsWith('0 cm.')) return false;
            grip.click();
            set(pickup, 'lift', 0);
            set(pickup, 'offset', 0);
            grip.click();
            if (!set(pickup, 'lift', 5).endsWith('5 cm.')) return false;
            grip.click();
            if (!pickup.querySelector('output').textContent.endsWith('0 cm.')) return false;
            return true;
          }
          const wrench = document.querySelector('[data-lab=wrench]');
          const quality = document.querySelector('[data-lab=quality]');
          const posture = document.querySelector('[data-lab=posture]');
          const beforeFlex = posture.querySelector('canvas').toDataURL();
          set(posture, 'flex', 1);
          const hinged = document.querySelector('[data-lab=hinged-pickup]');
          set(hinged, 'height', 1);
          set(hinged, 'closure', 100);
          return posture.querySelector('canvas').toDataURL() !== beforeFlex &&
            set(hinged, 'height', 6).endsWith('5 cm.') &&
            set(wrench, 'torque', 0.30).endsWith(cs ? 'Mimo GWS' : 'Outside GWS') &&
            set(wrench, 'force', 0.20).endsWith(cs ? 'Dosažitelné' : 'Achievable') &&
            set(quality, 'mu', 1).includes(cs ? '0,71 N' : '0.71 N') &&
            quality.querySelector('output .inline-math sup')?.textContent === '2';
        })()
    """), (filename, "interactive labs")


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
                check(view, f"index{suffix}.html", 13)
                check(view, f"kids{suffix}.html", 9)
        print("All four editions passed at desktop and mobile sizes.")
