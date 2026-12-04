{
  const cs = document.documentElement.lang === 'cs';
  const tr = (en, cz) => (cs ? cz : en);
  const number = new Intl.NumberFormat(cs ? 'cs-CZ' : 'en', { maximumFractionDigits: 2 });
  const decimal = (value) => number.format(value).replace('-', '−');
  const blue = '#0065bd';
  const amber = '#99520e';
  const ink = '#455e70';
  const grid = '#d6e2e8';
  const width = 520;
  const height = 300;

  const smooth = (s) => s ** 3 * (10 + s * (-15 + 6 * s));
  const smoothRate = (s) => 30 * s ** 2 * (1 - s) ** 2;
  const timedLabel = tr('Time', 'Čas');

  function setup(panel, title, diagram, controls, draw, playbackField) {
    panel.innerHTML = `
      <div class="lab-title">${title}</div>
      <canvas width="${width * 2}" height="${height * 2}" role="img" aria-label="${diagram}">${diagram}</canvas>
      <div class="controls">${controls}<button type="button" class="play-motion">${tr('Play', 'Přehrát')}</button></div>
      <output></output>`;
    const ctx = panel.querySelector('canvas').getContext('2d');
    ctx.scale(2, 2);
    ctx.font = '17px system-ui, sans-serif';
    const values = () =>
      Object.fromEntries(
        [...panel.querySelectorAll('input, select')].map((control) => [control.name, Number(control.value)]),
      );
    function update() {
      ctx.fillStyle = '#f6fafb';
      ctx.fillRect(0, 0, width, height);
      panel.querySelector('output').innerHTML = draw(ctx, values());
    }
    const position = panel.querySelector(`[name="${playbackField}"]`);
    const button = panel.querySelector('.play-motion');
    const slide = panel.closest('.slide');
    const min = Number(position.min);
    const max = Number(position.max);
    const step = Number(position.step);
    let frame = null;
    function pause() {
      if (frame !== null) cancelAnimationFrame(frame);
      frame = null;
      button.textContent = tr('Play', 'Přehrát');
    }

    button.addEventListener('click', () => {
      if (frame !== null) {
        pause();
        return;
      }
      const start = position.valueAsNumber === max ? min : position.valueAsNumber;
      const started = performance.now();
      button.textContent = tr('Pause', 'Pozastavit');
      function advance(now) {
        if (slide.hidden) {
          pause();
          return;
        }
        const progress = (now - started) / 3000;
        const offset = Math.round((start - min + progress * (max - min)) / step) * step;
        position.valueAsNumber = Math.min(max, Number((min + offset).toFixed(4)));
        update();
        if (position.valueAsNumber === max) pause();
        else frame = requestAnimationFrame(advance);
      }
      frame = requestAnimationFrame(advance);
    });

    panel.addEventListener('input', () => {
      pause();
      update();
    });
    update();
  }

  function range(name, title, max = 100, step = 1) {
    return `<label>${title}<input type="range" name="${name}" min="0" max="${max}" step="${step}" value="0"></label>`;
  }

  function select(name, title, options) {
    return `<label>${title}<select name="${name}">
      ${options.map(([value, label]) => `<option value="${value}">${label}</option>`).join('')}
    </select></label>`;
  }

  function path(ctx, points, color = blue, thickness = 3, dashed = false) {
    ctx.strokeStyle = color;
    ctx.lineWidth = thickness;
    ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [6, 6] : []);
    ctx.beginPath();
    points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function dot(ctx, [x, y], radius, color) {
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.fill();
  }

  function label(ctx, content, x, y, color = ink, align = 'left') {
    ctx.fillStyle = color;
    ctx.textAlign = align;
    ctx.fillText(content, x, y);
  }

  function samples(count, sample) {
    return Array.from({ length: count }, (_, i) => sample(i / (count - 1)));
  }

  function shapes(panel) {
    const kind = panel.dataset.lab;
    const kids = kind === 'shapes';
    const shapePicker = select('shape', tr('Shape', 'Tvar'), [
      [1, tr('Circle', 'Kružnice')],
      [0, tr('Line', 'Úsečka')],
    ]);
    const countPicker = select('count', kids ? tr('Dots', 'Tečky') : tr('Waypoints', 'Body dráhy'), [
      [6, '6'],
      [12, '12'],
      [24, '24'],
    ]);
    setup(
      panel,
      kids ? tr('Hand path', 'Dráha ruky') : tr('Cartesian reference', 'Kartézská reference'),
      tr('Waypoints and the line segments between them', 'Body dráhy a úsečky mezi nimi'),
      (kids ? shapePicker : '') + countPicker + range('progress', tr('Progress', 'Průběh')),
      (ctx, { shape, count, progress }) => {
        const circle = kids ? shape === 1 : kind === 'circle';
        const start = circle ? [349, 150] : [166, 69];
        const radius = 89;
        const center = [start[0] - radius, start[1]];
        const point = circle
          ? (s) => [center[0] + radius * Math.cos(2 * Math.PI * s), center[1] - radius * Math.sin(2 * Math.PI * s)]
          : (s) => [start[0] + 175 * s, start[1] + 175 * s];
        const segmentCount = circle ? count : count - 1;
        const waypoints = samples(segmentCount + 1, point);

        // Project world axes onto the plane of the diagram.
        const origin = circle ? center : start;
        path(
          ctx,
          [
            [84, origin[1]],
            [454, origin[1]],
          ],
          grid,
          1,
        );
        path(
          ctx,
          [
            [origin[0], 38],
            [origin[0], 262],
          ],
          grid,
          1,
        );
        if (!kids) {
          label(ctx, circle ? 'y' : 'x', 462, origin[1] + 6);
          label(ctx, circle ? 'z' : 'y', origin[0], 28, ink, 'center');
        }
        if (circle) {
          path(ctx, samples(100, point), '#66879e', 2, true);
          if (!kids) {
            path(ctx, [center, start], ink, 1, true);
            dot(ctx, center, 4, ink);
            label(ctx, 'R', 300, 137);
          }
        }
        path(ctx, waypoints);
        waypoints.forEach((p) => dot(ctx, p, 5, ink));
        const elapsed = (progress * segmentCount) / 100;
        const index = Math.min(segmentCount - 1, Math.floor(elapsed));
        const part = elapsed - index;

        // Follow the polygon between samples, so the effect of spacing is visible.
        const position = waypoints[index].map((value, axis) => value + part * (waypoints[index + 1][axis] - value));
        dot(ctx, position, 10, 'white');
        dot(ctx, position, 7, blue);
        label(ctx, circle ? tr('Start / end', 'Start / cíl') : tr('Start', 'Start'), start[0] + 15, start[1] + 6);
        if (!circle) label(ctx, tr('End', 'Cíl'), 355, 251);

        if (kids) return `${tr('Along the drawing', 'Podél obrázku')} · ${inlineMath(`${progress} %`)}`;
        if (circle)
          return tr(
            `Projection onto the ${inlineMath('<var>yz</var>')} plane · Dashed circle, solid chords`,
            `Průmět do roviny ${inlineMath('<var>yz</var>')} · Čárkovaná kružnice, plné tětivy`,
          );
        const fraction = progress / 100;
        const movement = number.format(5 * fraction);
        const x = fraction ? `+${movement}` : movement;
        const y = fraction ? `−${movement}` : movement;
        return [
          inlineMath(`<var>s</var> = ${number.format(fraction)}`),
          inlineMath(`Δ<var>x</var> = ${x} cm`),
          inlineMath(`Δ<var>y</var> = ${y} cm`),
        ].join(' · ');
      },
      'progress',
    );
  }

  function track(ctx, x, position, ticks, y) {
    path(
      ctx,
      [
        [x(0), y],
        [x(1), y],
      ],
      grid,
      4,
    );
    ticks.forEach((s) => dot(ctx, [x(s), y], 4, ink));
    dot(ctx, [x(position), y], 10, 'white');
    dot(ctx, [x(position), y], 7, blue);
  }

  function timing(panel) {
    const modes = select('ease', tr('Profile', 'Průběh'), [
      [0, tr('Constant speed', 'Konstantní rychlost')],
      [1, tr('Ease in and out', 'Plynulý rozjezd a zastavení')],
    ]);
    setup(
      panel,
      tr('Same line · Different timing', 'Stejná úsečka · Jiný průběh'),
      tr(
        'Hand position with equal-time sample markers and a speed-over-time plot',
        'Poloha ruky se vzorky po stejném čase a graf rychlosti',
      ),
      modes + range('time', timedLabel, 2, 0.01),
      (ctx, { ease, time }) => {
        const position = ease ? smooth : (s) => s;
        const speed = ease ? (s) => 2.5 * smoothRate(s) : () => 2.5;
        const x = (s) => 62 + 412 * s;
        const y = (v) => 250 - 22 * v;
        const phase = time / 2;

        track(ctx, x, position(phase), samples(9, position), 63);
        label(ctx, '0 cm', x(0), 40, ink, 'center');
        label(ctx, '5 cm', x(1), 40, ink, 'center');
        label(ctx, tr('Speed (cm/s)', 'Rychlost (cm/s)'), x(0), 119);
        for (const tick of [0, 2, 4]) {
          path(
            ctx,
            [
              [x(0), y(tick)],
              [x(1), y(tick)],
            ],
            grid,
            1,
          );
          label(ctx, tick, 51, y(tick) + 6, ink, 'right');
        }
        path(
          ctx,
          [
            [x(phase), 140],
            [x(phase), 250],
          ],
          ink,
          1,
          true,
        );
        path(
          ctx,
          samples(100, (s) => [x(s), y(speed(s))]),
        );
        dot(ctx, [x(phase), y(speed(phase))], 6, blue);
        label(ctx, '0 s', x(0), 278, ink, 'center');
        label(ctx, '2 s', x(1), 278, ink, 'center');
        return [
          inlineMath(`<var>t</var> = ${number.format(time)} s`),
          inlineMath(`${number.format(5 * position(phase))} cm`),
          inlineMath(`${number.format(speed(phase))} cm/s`),
        ].join(' · ');
      },
      'time',
    );
  }

  const switchTime = 0.8;
  const finishTime = 2;
  const oldPosition = (t) => 10 * smooth(t / finishTime);
  const oldVelocity = (t) => 5 * smoothRate(t / finishTime);
  const switchPosition = oldPosition(switchTime);
  const switchVelocity = oldVelocity(switchTime);
  const newGoal = 1;
  const duration = finishTime - switchTime;
  const delta = newGoal - switchPosition;
  // The carried velocity first reaches zero when the linear factor of v(u) is zero.
  const carriedTurnTime = switchTime + (duration * switchVelocity) / (3 * switchVelocity - (6 * delta) / duration);

  function replacement(t, carry) {
    if (t >= finishTime) return { position: newGoal, velocity: 0 };
    const u = (t - switchTime) / duration;
    const v0 = carry ? switchVelocity : 0;
    // Cubic Hermite segment with prescribed initial velocity and zero final velocity.
    const position = switchPosition + delta * u ** 2 * (3 - 2 * u) + v0 * duration * u * (1 - u) ** 2;
    const velocity = (1 - u) * (v0 + u * ((6 * delta) / duration - 3 * v0));
    return { position, velocity };
  }

  function preemption(panel) {
    const kids = panel.dataset.lab === 'turn';
    const modes = select('carry', tr('At switch', 'Při přepnutí'), [
      [0, tr('Restart from rest', 'Začít z klidu')],
      [1, tr('Carry velocity', 'Navázat rychlostí')],
    ]);
    setup(
      panel,
      tr(`New goal at ${inlineMath('0.8 s')}`, `Nový cíl v ${inlineMath('0,8 s')}`),
      tr(
        'Moving hand and new goal, with velocity before and after the switch',
        'Pohyb ruky a nový cíl s rychlostí před přepnutím a po něm',
      ),
      modes + range('time', timedLabel, finishTime, 0.01),
      (ctx, { carry, time }) => {
        const before = time < switchTime;
        const state = before
          ? { position: oldPosition(time), velocity: oldVelocity(time) }
          : replacement(time, carry);
        const x = (t) => 62 + (412 * t) / finishTime;
        const xHand = (s) => 62 + 412 * s;
        const y = (velocity) => 204 - 5.5 * velocity;
        const turnTime = carry ? carriedTurnTime : switchTime;

        track(ctx, xHand, state.position / 10, [], 72);
        dot(ctx, [xHand(newGoal / 10), 72], 5, amber);
        dot(ctx, [xHand(state.position / 10), 72], 7, blue);
        label(ctx, tr('New goal', 'Nový cíl'), xHand(newGoal / 10), 110, amber, 'center');
        label(ctx, tr('Original goal', 'Původní cíl'), xHand(1), 110, ink, 'right');

        // Indicate the currently selected direction even when the plot is read as a still.
        if (Math.abs(state.velocity) > 0.025) {
          const hand = xHand(state.position / 10);
          const direction = Math.sign(state.velocity);
          const tip = hand + direction * 24;
          path(
            ctx,
            [
              [hand, 46],
              [tip, 46],
              [tip - direction * 6, 40],
            ],
            blue,
            2,
          );
          path(
            ctx,
            [
              [tip, 46],
              [tip - direction * 6, 52],
            ],
            blue,
            2,
          );
        }
        if (kids) {
          const turnX = xHand(replacement(turnTime, carry).position / 10);
          label(ctx, tr('End of forward motion', 'Konec pohybu vpřed'), turnX, 26, amber, 'center');
          path(
            ctx,
            [
              [turnX, 34],
              [turnX, 60],
            ],
            amber,
            2,
            true,
          );
          dot(ctx, [turnX, 60], 4, amber);
        }

        label(
          ctx,
          kids
            ? tr('Direction and speed', 'Směr a rychlost')
            : tr('Signed velocity (cm/s)', 'Rychlost se znaménkem (cm/s)'),
          x(0),
          136,
        );
        for (const tick of [-8, 0, 8]) {
          path(
            ctx,
            [
              [x(0), y(tick)],
              [x(2), y(tick)],
            ],
            grid,
            1,
          );
          label(ctx, decimal(tick), 51, y(tick) + 6, ink, 'right');
        }
        path(
          ctx,
          [
            [x(switchTime), 147],
            [x(switchTime), 257],
          ],
          ink,
          1,
          true,
        );
        path(
          ctx,
          samples(60, (s) => [x(s * switchTime), y(oldVelocity(s * switchTime))]),
        );
        if (!carry) {
          path(
            ctx,
            [
              [x(switchTime), y(oldVelocity(switchTime))],
              [x(switchTime), y(0)],
            ],
            amber,
            2,
            true,
          );
          dot(ctx, [x(switchTime), y(oldVelocity(switchTime))], 5, '#f6fafb');
          dot(ctx, [x(switchTime), y(oldVelocity(switchTime))], 2, blue);
        }
        path(
          ctx,
          samples(60, (s) => {
            const t = switchTime + s * duration;
            return [x(t), y(replacement(t, carry).velocity)];
          }),
          amber,
        );
        if (kids) {
          dot(ctx, [x(turnTime), y(0)], 7, amber);
          dot(ctx, [x(turnTime), y(0)], 4, 'white');
        }
        dot(ctx, [x(time), y(state.velocity)], 6, before ? blue : amber);
        label(ctx, '0 s', x(0), 282, ink, 'center');
        label(ctx, `${number.format(switchTime)} s`, x(switchTime), 282, ink, 'center');
        label(ctx, '2 s', x(2), 282, ink, 'center');
        const direction =
          state.velocity > 0.025
            ? tr('Right', 'Doprava')
            : state.velocity < -0.025
              ? tr('Left', 'Doleva')
              : tr('Still', 'V klidu');
        const timeLabel = inlineMath(`<var>t</var> = ${number.format(time)} s`);
        return kids
          ? [
              timeLabel,
              `${tr('Turn at', 'Otočka v')} ${inlineMath(`${number.format(turnTime)} s`)}`,
              direction,
            ].join(' · ')
          : [
              timeLabel,
              inlineMath(`<var>p</var> = ${decimal(state.position)} cm`),
              inlineMath(`<var>v</var> = ${decimal(state.velocity)} cm/s`),
            ].join(' · ');
      },
      'time',
    );
  }

  for (const panel of document.querySelectorAll('[data-lab]')) {
    if (panel.dataset.lab === 'timing') timing(panel);
    else if (['preemption', 'turn'].includes(panel.dataset.lab)) preemption(panel);
    else shapes(panel);
  }
}
