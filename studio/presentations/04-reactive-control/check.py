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
              const panel = document.querySelector('#slide-16 [data-lab=manipulability]');
              const elbow = panel.querySelector('[name=elbow]');
              const shoulder = panel.querySelector('[name=shoulder]');
              const output = panel.querySelector('output');
              const canvas = panel.querySelector('canvas');
              const set = (slider, value) => {
                slider.value = value;
                slider.dispatchEvent(new Event('input', {bubbles: true}));
              };
              const speeds = () => [...output.querySelectorAll('span')].map(span =>
                parseFloat(span.textContent.replace(',', '.')));
              if (speeds()[1] <= 0) return false;
              set(elbow, 0);
              const before = canvas.toDataURL();
              set(shoulder, 30);
              const [major, minor] = speeds();
              return before !== canvas.toDataURL() && major === 0.913 && minor === 0;
            })()
        """), (filename, "manipulability ellipse at full extension")
        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('#slide-11 [data-lab=arm-inverse]');
              const methods = [...panel.querySelectorAll('option')].map(option => option.value);
              if (methods.join() !== 'inverse,pinv,transpose' || panel.querySelector('[name=lambda]')) return false;
              const speed = panel.querySelector('[name=speed]');
              const canvas = panel.querySelector('canvas');
              const output = panel.querySelector('output');
              if (speed.value !== '1' || !/0[.,]013 rad[/]s/.test(output.textContent)) return false;
              const initial = canvas.toDataURL();
              speed.value = '2';
              speed.dispatchEvent(new Event('input'));
              if (speed.getAttribute('aria-valuetext') !== '2 cm/s' ||
                  canvas.toDataURL() === initial || !/0[.,]026 rad[/]s/.test(output.textContent)) return false;
              speed.value = '10';
              speed.dispatchEvent(new Event('input'));
              const method = panel.querySelector('[name=method]');
              method.value = 'transpose';
              method.dispatchEvent(new Event('change'));
              return /0[.,]083 m[/]s$/.test(output.textContent);
            })()
        """), (filename, "slide 11 desired speed")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('#slide-18 [data-lab=simulator-drop]');
              const options = [...panel.querySelectorAll('[aria-pressed]')];
              const video = panel.querySelector('video');
              const drop = panel.querySelector('.drop-balls');
              if (options.length !== 4 || !drop.disabled) return false;
              options[2].click();
              return !drop.disabled && video.poster.endsWith('/drop-3.jpg') &&
                video.querySelector('source').src.endsWith('/drop-3.webm');
            })()
        """), (filename, "exercise preview")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=arm-damped]');
              const angle = panel.querySelector('[name=angle]');
              const method = panel.querySelector('[name=method]');
              const lambda = panel.querySelector('[name=lambda]');
              const output = panel.querySelector('output');
              const rates = () => [...output.textContent.matchAll(/[0-9]+[.,][0-9]+/g)]
                .slice(-2).map(value => Number(value[0].replace(',', '.')));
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
              for (const degrees of [0, 5]) {
                set(angle, degrees);
                set(method, 'pinv', 'change');
                const expected = output.textContent;
                set(method, 'dls', 'change');
                set(lambda, 0);
                if (lambda.valueAsNumber !== 0 || output.textContent !== expected) return false;
              }
              set(angle, 60);
              set(method, 'dls', 'change');
              set(lambda, 0.10);
              const matrix = () => [...panel.querySelectorAll('[data-matrix=method] mn')]
                .map(cell => Number(cell.textContent.replace('−', '-').replace(',', '.'))).join();
              if (matrix() !== '0.867,1.924,-3.423,-1.635') return false;
              set(lambda, 0.40);
              if (matrix() === '0.867,1.924,-3.423,-1.635') return false;
              set(method, 'transpose', 'change');
              const [transposeRate, transposeError] = rates();
              return straightRate === 0 && straightError === 0.10 &&
                transposeRate > 0 && transposeError === 0.083;
            })()
        """), (filename, "Jacobian lab")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('#slide-10 [data-lab=arm]');
              const count = panel.querySelector('[name=joints]');
              const joints = () => [...panel.querySelectorAll('[data-joint]')];
              const rows = () => [...panel.querySelectorAll('[data-matrix=jacobian] mtr')].map(row =>
                [...row.querySelectorAll('mn')].map(cell => Number(cell.textContent.replace('−', '-').replace(',', '.'))));
              const dimensions = [...panel.closest('.slide').querySelectorAll('li .inline-math')]
                .map(expression => expression.textContent).join();
              const jointNotation = panel.closest('.slide').querySelector('article > p .inline-math > var');
              function set(slider, value) {
                slider.value = value;
                slider.dispatchEvent(new Event('input', { bubbles: true }));
              }
              if (panel.querySelector('select, button, .legend, output') ||
                  panel.querySelectorAll('[data-matrix]').length !== 1 ||
                  jointNotation?.textContent !== 'n' ||
                  dimensions !== '2 × n,2 × 2,3 × n,3 × 6,6 × n') return false;
              if (count.valueAsNumber !== 2 || rows().map(row => row.length).join() !== '2,2') return false;
              for (let n = 3; n <= 7; n++) {
                set(count, n);
                if (joints().length !== n || rows().map(row => row.length).join() !== n + ',' + n) return false;
              }
              joints().forEach(slider => set(slider, 0));
              set(joints()[6], 90);
              if (rows()[0].join() !== Array(7).fill(-0.063).join() ||
                  rows()[1].join() !== '0.767,0.317,0.253,0.19,0.127,0.063,0') return false;
              location.hash = 'slide-10';
              show();
              if (document.documentElement.scrollWidth > innerWidth + 1 ||
                  (innerWidth >= 1000 && document.documentElement.scrollHeight > innerHeight + 1)) return false;
              set(count, 2);
              set(count, 7);
              return joints()[6].valueAsNumber === 90;
            })()
        """), (filename, "Jacobian-only explorer")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=arm-inverse]');
              const angle = panel.querySelector('[name=angle]');
              const method = panel.querySelector('[name=method]');
              const output = panel.querySelector('output');
              const cells = name => [...panel.querySelectorAll('[data-matrix=' + name + '] mn')]
                .map(cell => Number(cell.textContent.replace('−', '-').replace(',', '.')));
              const matrixIs = (name, expected) => cells(name).join() === expected.join();
              if (method.value !== 'transpose') return false;
              method.value = 'inverse';
              method.dispatchEvent(new Event('change'));
              if (!matrixIs('jacobian', [-0.329, -0.329, 0.64, 0.19]) ||
                  !matrixIs('method', [1.283, 2.222, -4.322, -2.222])) return false;
              const inverseOutput = output.textContent;
              method.value = 'pinv';
              method.dispatchEvent(new Event('change'));
              if (!matrixIs('method', [1.283, 2.222, -4.322, -2.222]) ||
                  output.textContent !== inverseOutput) return false;
              method.value = 'inverse';
              method.dispatchEvent(new Event('change'));
              angle.value = '0';
              angle.dispatchEvent(new Event('input'));
              if (cells('method').length || !output.textContent.includes('singul')) return false;
              angle.value = '60';
              angle.dispatchEvent(new Event('input'));
              if (output.textContent !== inverseOutput) return false;

              method.value = 'transpose';
              method.dispatchEvent(new Event('change'));
              if (!matrixIs('method', [-0.329, 0.64, -0.329, 0.19]) ||
                  (output.textContent.match(/−0[.,]033 rad[/]s/g) ?? []).length !== 2) return false;

              angle.value = '0';
              angle.dispatchEvent(new Event('input'));
              method.value = 'pinv';
              method.dispatchEvent(new Event('change'));
              const valid = matrixIs('jacobian', [0, 0, 0.83, 0.38]) &&
                matrixIs('method', [0, 0.996, 0, 0.456]);
              angle.value = '60';
              angle.dispatchEvent(new Event('input'));
              method.value = 'transpose';
              method.dispatchEvent(new Event('change'));
              return valid;
            })()
        """), (filename, "live Jacobian matrices")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=arm-inverse]');
              const shoulder = panel.querySelector('[name=shoulder]');
              const elbow = panel.querySelector('[name=angle]');
              const method = panel.querySelector('[name=method]');
              const output = panel.querySelector('output');
              const error = () => Number(output.textContent.match(/([0-9]+[.,][0-9]+) m[/]s$/)[1].replace(',', '.'));
              function set(field, value, event = 'input') {
                field.value = value;
                field.dispatchEvent(new Event(event));
              }
              if (method.value !== 'transpose' || error() !== 0.083) return false;
              const original = panel.querySelector('[data-matrix=jacobian]').textContent;
              set(shoulder, 20);
              if (panel.querySelector('[data-matrix=jacobian]').textContent === original || error() <= 0) return false;
              set(method, 'inverse', 'change');
              if (error() !== 0) return false;
              set(elbow, 0);
              set(method, 'pinv', 'change');
              if (error() !== 0.094) return false;
              const examples = [...document.querySelectorAll('.arm-lab')];
              return examples.length === 2 && examples.every(example => {
                const matrix = example.querySelector('[data-matrix=jacobian]');
                const before = matrix.textContent;
                set(example.querySelector('[name=shoulder]'), -15);
                const afterShoulder = matrix.textContent;
                set(example.querySelector('[name=angle]'), 85);
                return afterShoulder !== before && matrix.textContent !== afterShoulder;
              });
            })()
        """), (filename, "transpose lab with both joint angles")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('#slide-12 [data-lab=arm-rrmc]');
              const field = name => panel.querySelector('[name=' + name + ']');
              const output = panel.querySelector('output');
              const canvas = panel.querySelector('canvas');
              const method = field('method');
              if ([...method.options].map(o => o.value).join() !== 'inverse,pinv,transpose,scaled-transpose' ||
                  field('angle') || field('shoulder') || field('turn') ||
                  field('x').value !== '-4' || field('y').value !== '26') return false;
              for (const option of method.options) {
                field('reset').click();
                method.value = option.value;
                method.dispatchEvent(new Event('change'));
                const initial = canvas.toDataURL();
                field('step').click();
                if (field('step').disabled || canvas.toDataURL() === initial) return false;
                const scaled = method.value === 'scaled-transpose';
                let previous = 0.392;
                let changed = false;
                if (scaled && !/α = 0[.,]392/.test(output.textContent)) return false;
                for (let i = 0; i < 1200 && !field('step').disabled; ++i) {
                  field('step').click();
                  if (scaled) {
                    const alpha = Number(output.textContent.split('α = ')[1]?.replace(',', '.'));
                    if (!(alpha >= 0 && alpha <= 0.6 && alpha <= 0.7 * previous + 0.3 * 0.6 + 0.001)) return false;
                    if (alpha !== previous) changed = true;
                    previous = alpha;
                  }
                }
                if (!/Target reached|Cíl dosažen/.test(output.textContent)) return false;
                if (scaled && !changed) return false;
              }
              const set = (name, value) => {
                field(name).value = value;
                field(name).dispatchEvent(new Event('input'));
              };
              // Zero offsets after a completed move capture the current tip pose.
              set('x', 0); set('y', 0);
              if (!field('step').disabled || !/0[.,]00 mm/.test(output.textContent)) return false;
              set('x', 4);
              if (field('run').disabled || !/40[.,]00 mm/.test(output.textContent)) return false;
              field('run').click();
              if (!/Pause|Pozastavit/.test(field('run').textContent)) return false;
              field('run').click();
              field('reset').click();
              set('x', 20); set('y', -20);
              // This target lies outside the arm's reach. The controller still runs.
              if (field('run').disabled || field('step').disabled) return false;
              field('step').click();
              return /(?:Step|Krok) 1 ·/.test(output.textContent) && !field('run').disabled;
            })()
        """), (filename, "relative target and RRMC convergence")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('#slide-15 [data-lab=arm-rrmc][data-damping]');
              const field = name => panel.querySelector('[name=' + name + ']');
              const output = panel.querySelector('output');
              const method = field('method');
              const damping = field('lambda');
              if (method.value !== 'dls' || field('x').value !== '15' || field('y').value !== '0') return false;
              const speed = () => parseFloat(output.querySelector('[data-joint-speed]').textContent.replace(',', '.'));
              function measure(solver, value) {
                field('reset').click();
                method.value = solver;
                method.dispatchEvent(new Event('change'));
                damping.value = value;
                damping.dispatchEvent(new Event('input'));
                const elbow = () => parseFloat(output.querySelector('[data-elbow-angle]').textContent.replace(',', '.'));
                const initialSpeed = speed();
                field('step').click();
                const firstSpeed = speed();
                for (let i = 1; i < 79; i++) field('step').click();
                const before = elbow();
                field('step').click();
                const error = parseFloat(output.textContent.match(/([0-9.,]+) mm/)[1].replace(',', '.'));
                return {before, after: elbow(), error, initialSpeed, firstSpeed, speed: speed()};
              }
              const undamped = measure('dls', 0);
              const pseudoinverse = measure('pinv', 0);
              const damped = measure('dls', 0.10);
              return undamped.before * undamped.after < 0 && Math.abs(undamped.before - undamped.after) > 5 &&
                [undamped, pseudoinverse, damped].every(run => run.initialSpeed === 0 && run.firstSpeed > 0) &&
                damped.speed === 0 && undamped.speed > 1 && undamped.speed === pseudoinverse.speed &&
                undamped.before === pseudoinverse.before && undamped.after === pseudoinverse.after &&
                Math.max(Math.abs(damped.before), Math.abs(damped.after)) < 0.1 &&
                [undamped, damped].every(run => run.error > 19 && run.error < 21) && !field('step').disabled;
            })()
        """), (filename, "iterative damping at the same goal")

        assert evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=arm-rrmc]');
              const field = name => panel.querySelector('[name=' + name + ']');
              const ctx = panel.querySelector('canvas').getContext('2d');
              const set = (name, value) => {
                field(name).value = value;
                field(name).dispatchEvent(new Event('input'));
              };
              // Read the two drawn joint centres to check the camera independently
              // of the arm's rotation and the target's position.
              let joints = [];
              const arc = ctx.arc;
              ctx.arc = function(x, y, radius, ...rest) {
                if (radius === 11) joints = [];
                if (radius === 11 || radius === 9 || radius === 5) joints.push([x, y]);
                return arc.call(this, x, y, radius, ...rest);
              };
              try {
                field('reset').click();
                const [base, elbow, tip] = joints;
                if (Math.abs(base[0] + tip[0] - ctx.canvas.width) > 1 ||
                    Math.abs(base[1] + tip[1] - ctx.canvas.height) > 1 ||
                    Number(field('x').min) >= -20) return false;
                const length = Math.hypot(elbow[0] - base[0], elbow[1] - base[1]);
                const fixed = () => joints[0].join() === base.join() &&
                  Math.abs(Math.hypot(joints[1][0] - base[0], joints[1][1] - base[1]) - length) < 1e-8;
                field('method').value = 'inverse';
                field('method').dispatchEvent(new Event('change'));
                for (let move = 0; move < 2; move++) {
                  set('x', 10); set('y', 16);
                  if (!fixed()) return false;
                  for (let i = 0; i < 100 && !field('step').disabled; i++) {
                    field('step').click();
                    if (!fixed()) return false;
                  }
                  if (!/Target reached|Cíl dosažen/.test(panel.querySelector('output').textContent)) return false;
                }
                set('x', 0); set('y', 0);
                return Number(field('x').min) < -20 && fixed();
              } finally {
                ctx.arc = arc;
                field('reset').click();
              }
            })()
        """), (filename, "fixed RRMC base, scale and offset limits")

        assert evaluate(page, """
            location.hash = 'slide-12';
            show();
            true;
        """)
        start_run = """
            (() => {
              const panel = document.querySelector('[data-lab=arm-rrmc]');
              for (const [name, value] of [['x', -4], ['y', 26]]) {
                const field = panel.querySelector('[name=' + name + ']');
                field.value = value;
                field.dispatchEvent(new Event('input'));
              }
              panel.querySelector('[name=run]').click();
              return panel.querySelector('output').textContent;
            })()
        """
        initial = evaluate(page, start_run)
        loop = QEventLoop()
        QTimer.singleShot(250, loop.quit)
        loop.exec()
        after = evaluate(page, """
            (() => {
              const panel = document.querySelector('[data-lab=arm-rrmc]');
              panel.querySelector('[name=run]').click();
              return panel.querySelector('output').textContent;
            })()
        """)
        assert after != initial, (filename, "automatic RRMC steps")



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
                check(view, f"index{suffix}.html", 19)
                check(view, f"kids{suffix}.html", 10)
        print("All four editions passed at desktop and mobile sizes.")
