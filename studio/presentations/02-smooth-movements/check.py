"""Open the generated Exercise 2 editions from disk in Qt WebEngine."""
import os
from pathlib import Path
import tempfile

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--disable-gpu")
os.environ.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")

from PySide6.QtCore import QEventLoop, QTimer, QUrl
from PySide6.QtTest import QTest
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
    view.loadFinished.connect(loop.quit)
    view.load(QUrl.fromLocalFile(str(FOLDER / filename)))
    QTimer.singleShot(10000, loop.quit)
    loop.exec()
    view.loadFinished.disconnect(loop.quit)
    page = view.page()

    assert evaluate(page, "slides.length") == count
    for i in range(1, count + 1):
        assert evaluate(page, f"""
            location.hash = 'slide-{i}'; show();
            (() => {{
              const slide = document.querySelector('.slide:not([hidden])');
              return slide.id === 'slide-{i}' &&
                document.querySelector('.language').hash === '#slide-{i}' &&
                [...slide.querySelectorAll('img')].every(img => img.naturalWidth > 0) &&
                [...slide.querySelectorAll('.equation:has(math)')]
                  .every(equation => equation.scrollWidth <= equation.clientWidth + 1) &&
                document.documentElement.scrollWidth <= innerWidth + 1 &&
                (innerWidth < 1920 || document.documentElement.scrollHeight <= innerHeight + 1);
            }})()
        """), (filename, i)

    assert evaluate(page, """
        (() => {
          const cs = document.documentElement.lang === 'cs';
          const kids = document.body.classList.contains('kids');
          const videos = [...document.querySelectorAll('video')];
          if (videos.length !== (kids ? 5 : 6)) return false;
          if (videos.some(video => video.readyState < 1 || video.error ||
            video.videoWidth !== 1440 || video.videoHeight !== 960 || video.duration < 4)) return false;

          const questions = [...document.querySelectorAll('details.question')];
          if (questions.length !== (kids ? 11 : 15)) return false;
          for (const question of questions) {
            if (question.open || !question.querySelector('p')?.textContent.trim()) return false;
            const summary = question.querySelector('summary');
            summary.click();
            if (!question.open) return false;
            summary.click();
            if (question.open) return false;
          }

          function change(panel, name, value) {
            const field = panel.querySelector('[name=' + name + ']');
            field.value = value;
            field.dispatchEvent(new Event('input', { bubbles: true }));
            return panel.querySelector('output').textContent;
          }

          const path = document.querySelector(kids ? '[data-lab=shapes]' : '[data-lab=circle]');
          if ([...document.querySelectorAll('[data-lab] input[type=range]')]
              .some(slider => slider.valueAsNumber !== 0)) return false;
          const canvas = path.querySelector('canvas');
          const before = canvas.toDataURL();
          change(path, 'count', 12);
          if (canvas.toDataURL() === before) return false;
          const withMorePoints = canvas.toDataURL();
          change(path, 'progress', 50);
          if (canvas.toDataURL() === withMorePoints) return false;
          if (!kids) {
            const line = document.querySelector('[data-lab=line]');
            const half = change(line, 'progress', 50);
            if (half !== (cs ? 's = 0,5 · Δx = +2,5 cm · Δy = −2,5 cm'
                             : 's = 0.5 · Δx = +2.5 cm · Δy = −2.5 cm')) return false;
          }

          const timing = document.querySelector('[data-lab=timing]');
          const constant = change(timing, 'time', 0);
          const easing = change(timing, 'ease', 1);
          if (!constant.endsWith(cs ? '2,5 cm/s' : '2.5 cm/s')) return false;
          if (!easing.endsWith('0 cm/s')) return false;
          if (!change(timing, 'time', 2).endsWith('5 cm · 0 cm/s')) return false;

          const turn = document.querySelector(kids ? '[data-lab=turn]' : '[data-lab=preemption]');
          change(turn, 'time', 0.8);
          const restart = change(turn, 'carry', 0);
          const carry = change(turn, 'carry', 1);
          if (kids) return restart.endsWith(cs ? 'Otočka v 0,8 s · V klidu' : 'Turn at 0.8 s · Still') &&
            carry.endsWith(cs ? 'Otočka v 1,08 s · Doprava' : 'Turn at 1.08 s · Right') &&
            change(turn, 'time', 1.4).endsWith(cs ? 'Doleva' : 'Left');
          return restart.endsWith('v = 0 cm/s') &&
            carry.endsWith(cs ? 'v = 8,64 cm/s' : 'v = 8.64 cm/s') &&
            change(turn, 'time', 2).endsWith('p = 1 cm · v = 0 cm/s');
        })()
    """), filename

    start = evaluate(page, """
        (() => {
          const lab = document.querySelector('[data-lab=timing]');
          location.hash = lab.closest('.slide').id;
          show();
          lab.querySelector('[name=time]').value = '0';
          lab.querySelector('.play-motion').click();
          return lab.querySelector('.play-motion').textContent;
        })()
    """)
    assert start == ("Pozastavit" if "-cs" in filename else "Pause"), filename
    QTest.qWait(250)
    assert evaluate(page, "document.querySelector('[data-lab=timing] [name=time]').valueAsNumber") > 0, filename
    assert evaluate(page, """
        location.hash = 'slide-1';
        show();
        location.hash;
    """) == "#slide-1", filename
    QTest.qWait(100)
    assert evaluate(page, "document.querySelector('[data-lab=timing] .play-motion').textContent") == (
        "Přehrát" if "-cs" in filename else "Play"
    ), filename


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
                check(view, f"index{suffix}.html", 15)
                check(view, f"kids{suffix}.html", 10)
        print("All four editions passed at desktop and mobile sizes.")
