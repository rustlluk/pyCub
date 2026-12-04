(() => {
  const cs = document.documentElement.lang === 'cs';
  const kids = document.body.classList.contains('kids');
  const label = (en, cz) => (cs ? cz : en);
  const number = new Intl.NumberFormat(cs ? 'cs-CZ' : 'en', {
    minimumFractionDigits: 2,
    maximumFractionDigits: 2,
  });
  const ink = '#182c40';
  const blue = '#0065bd';
  const green = '#15796c';
  const orange = '#a6520a';
  const muted = '#718a9a';

  function line(ctx, points, color, width = 2) {
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.moveTo(...points[0]);
    points.slice(1).forEach((point) => ctx.lineTo(...point));
    ctx.stroke();
  }

  function dot(ctx, x, y, radius, color) {
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.fill();
  }

  function arrow(ctx, [x, y], [dx, dy], color, width = 3) {
    const length = Math.hypot(dx, dy);
    const ux = dx / length;
    const uy = dy / length;
    const tip = [x + dx, y + dy];
    line(ctx, [[x, y], tip], color, width);
    line(
      ctx,
      [
        [tip[0] - 10 * ux + 5 * uy, tip[1] - 10 * uy - 5 * ux],
        tip,
        [tip[0] - 10 * ux - 5 * uy, tip[1] - 10 * uy + 5 * ux],
      ],
      color,
      width,
    );
  }

  function polygon(ctx, points, fill, border) {
    ctx.beginPath();
    ctx.moveTo(...points[0]);
    points.slice(1).forEach((point) => ctx.lineTo(...point));
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.strokeStyle = border;
    ctx.lineWidth = 2;
    ctx.stroke();
  }

  function diagram(panel, title, caption, sliders, draw) {
    panel.innerHTML = `
      <div class="lab-title">${title}</div>
      <canvas width="600" height="270" role="img" aria-label="${caption}"></canvas>
      <div class="controls">${sliders
        .map(
          (slider) => `<label class="grasp-slider">
        <span${slider.describe ? ' class="material-label"' : ''}>${slider.label}</span>
        <input type="range" name="${slider.name}" min="${slider.min}" max="${slider.max}"
          step="${slider.step}" value="${slider.value}">
        <span class="value inline-math" aria-hidden="true"></span>
      </label>`,
        )
        .join('')}</div>
      <output aria-live="polite"></output>`;

    const ctx = panel.querySelector('canvas').getContext('2d');
    const output = panel.querySelector('output');
    const inputs = [...panel.querySelectorAll('input')];

    function update() {
      const values = inputs.map((input, i) => {
        const value = input.valueAsNumber;
        const formatted = (sliders[i].step < 1 ? number.format(value) : String(value)).replace('-', '−');
        const unit = sliders[i].unit || '';
        const examples = sliders[i].describe?.(value);
        if (examples) input.previousElementSibling.innerHTML = `${sliders[i].label} (${examples})`;
        input.nextElementSibling.textContent = formatted + unit;
        input.setAttribute('aria-valuetext', formatted + unit + (examples ? `, ${examples}` : ''));
        return value;
      });
      ctx.clearRect(0, 0, 600, 270);
      ctx.font = '17px system-ui, sans-serif';
      ctx.textAlign = 'left';
      output.innerHTML = draw(ctx, ...values);
      output.hidden = !output.textContent;
    }

    inputs.forEach((input) => input.addEventListener('input', update));
    update();
  }

  const frictionSlider = (name) => ({
    name: 'mu',
    label: name,
    min: 0,
    max: 1,
    step: 0.05,
    value: 0.5,
  });

  function contactLab(panel) {
    diagram(
      panel,
      label('Inclined plane · Friction cone', 'Nakloněná rovina · Třecí kužel'),
      label(
        'An object on an incline, with gravity and the contact force needed to keep it still.',
        'Předmět na nakloněné rovině, tíha a kontaktní síla potřebná k jeho udržení v klidu.',
      ),
      [
        {
          ...frictionSlider(`${label('Friction', 'Tření')} ${inlineMath('<var>μ</var>')}`),
          describe: (mu) => {
            const materials = [
              [0.25, 0.5, 'wood', 'dřevo'],
              [0.2, 0.2, 'wood', 'dřevo'],
              [0.2, 0.6, 'metal', 'kov'],
              [0.6, 0.85, 'rubber', 'guma'],
              [0.6, 0.65, 'concrete', 'beton'],
              [0.3, 0.5, 'leather', 'kůže'],
              [0.25, 0.4, 'glass', 'sklo'],
              [0.2, 0.4, 'plastic', 'plast'],
              [0.04, 0.1, 'PTFE', 'PTFE'],
              [0.0, 0.05, 'ice', 'led'],
            ];
            const matches = materials.filter(([min, max]) => mu >= min - 1e-9 && mu <= max + 1e-9);
            const prior = materials.filter(([, max]) => max < mu);
            const midpointDistance = ([min, max]) => Math.abs(mu - (min + max) / 2);
            const chosen = matches.length
              ? matches.reduce((best, item) => (midpointDistance(item) < midpointDistance(best) ? item : best))
              : prior.length
                ? prior.reduce((best, item) => (item[1] > best[1] ? item : best))
                : materials.reduce((best, item) => (item[0] < best[0] ? item : best));
            const [, , en, cz] = chosen;
            return label(en, cz);
          },
        },
        {
          name: 'mass',
          label: label('Object mass', 'Hmotnost předmětu'),
          min: 0.05,
          max: 0.2,
          step: 0.01,
          value: 0.1,
          unit: ' kg',
        },
        {
          name: 'angle',
          label: label('Incline angle', 'Sklon roviny'),
          min: 0,
          max: 70,
          step: 1,
          value: 25,
          unit: '°',
        },
      ],
      (ctx, mu, mass, angle) => {
        const x = 160;
        const y = 175;
        const radians = (angle * Math.PI) / 180;
        const n = [Math.sin(radians), -Math.cos(radians)];
        const downhill = [Math.cos(radians), Math.sin(radians)];
        const weight = mass * 9.81;
        const normal = weight * Math.cos(radians);
        const tangent = weight * Math.sin(radians);
        const scale = 45;
        const point = (a, b) => [x + a * n[0] + b * downhill[0], y + a * n[1] + b * downhill[1]];
        polygon(ctx, [point(0, 0), point(100, 100 * mu), point(100, -100 * mu)], '#deecfa99', blue);
        line(ctx, [point(0, -90), point(0, 90)], '#a66b3c', 7);
        polygon(ctx, [point(0, -28), point(0, 28), point(36, 28), point(36, -28)], '#c7e4c4', green);
        arrow(ctx, [x, y], [normal * scale * n[0], normal * scale * n[1]], blue);
        if (tangent > 0) {
          arrow(
            ctx,
            point(normal * scale, 0),
            [-tangent * scale * downhill[0], -tangent * scale * downhill[1]],
            green,
          );
        }
        arrow(ctx, [x, y], [0, -weight * scale], orange, 3.5);
        arrow(ctx, point(18, 0), [0, weight * scale], ink);
        dot(ctx, x, y, 5, ink);
        ctx.textAlign = 'left';
        ctx.font = '17px system-ui, sans-serif';
        ctx.fillStyle = blue;
        ctx.fillText(`${label('Normal force fₙ', 'Normálová síla fₙ')}: ${number.format(normal)} N`, 300, 75);
        ctx.fillStyle = green;
        ctx.fillText(
          `${label('Required friction force fₜ', 'Potřebná třecí síla fₜ')}: ${number.format(tangent)} N`,
          300,
          110,
          295,
        );
        ctx.fillStyle = orange;
        ctx.fillText(
          `${label('Required contact force f', 'Potřebná kontaktní síla f')}: ${number.format(weight)} N`,
          300,
          145,
          295,
        );
        ctx.fillStyle = ink;
        ctx.fillText(
          `${label('Gravitational force mg', 'Gravitační síla mg')}: ${number.format(weight)} N`,
          300,
          185,
          295,
        );
        ctx.fillStyle = blue;
        ctx.fillText(label('Blue area: friction cone', 'Modrá oblast: třecí kužel'), 300, 220);
        return tangent <= mu * normal + 1e-10
          ? label('Required force inside cone · holds', 'Potřebná síla uvnitř kužele · drží')
          : label('Required force outside cone · slips', 'Potřebná síla mimo kužel · proklouzne');
      },
    );
  }

  function frictionLab(panel) {
    diagram(
      panel,
      kids
        ? label('Two fingers and a ball', 'Dva prsty a míček')
        : label('Static model · Two contacts', 'Statický model · Dva kontakty'),
      label(
        'Opposing fingers on a ball. Shaded wedges show the friction cones and arrows show the required ' +
          'forces.',
        'Prsty svírají míček z obou stran. Vybarvené oblasti ukazují třecí kužely, šipky požadované síly.',
      ),
      [
        frictionSlider(
          kids ? label('Friction', 'Tření') : `${label('Friction', 'Tření')} ${inlineMath('<var>μ</var>')}`,
        ),
        {
          name: 'normal',
          label: kids ? label('Squeeze', 'Sevření') : label('Squeeze per finger', 'Sevření na prst'),
          min: 0.25,
          max: 3,
          step: 0.05,
          value: 1.25,
          unit: ' N',
        },
        ...(kids
          ? []
          : [
              {
                name: 'mass',
                label: label('Object mass', 'Hmotnost předmětu'),
                min: 0.05,
                max: 0.2,
                step: 0.01,
                value: 0.1,
                unit: ' kg',
              },
            ]),
      ],
      (ctx, mu, normal, mass = 0.1) => {
        const required = (mass * 9.81) / 2;
        const supported = mu * normal >= required;
        const y = 131;
        const color = supported ? green : orange;
        dot(ctx, 300, y, 72, '#c7e4c4');
        for (const sign of [-1, 1]) {
          const contact = 300 + sign * 72;
          const stop = contact + sign * 46;
          line(
            ctx,
            [
              [stop, y],
              // The round cap ends at the ball's surface, not inside it.
              [contact + sign * 17, y],
            ],
            '#a2b9c9',
            34,
          );
          const edge = contact - sign * 95;
          polygon(
            ctx,
            [
              [contact, y],
              [edge, y - 95 * mu],
              [edge, y + 95 * mu],
            ],
            '#deecfa99',
            blue,
          );
          arrow(ctx, [contact, y], [-sign * 30 * normal, -30 * required], color, 3.5);
          dot(ctx, contact, y, 5, ink);
        }
        arrow(ctx, [300, y], [0, 26 + 260 * mass], ink);
        ctx.fillStyle = ink;
        ctx.textAlign = 'center';
        ctx.fillText(kids ? label('Weight', 'Tíha') : 'mg', 300, 225);
        const status = supported ? label('Holds', 'Drží') : label('Would slip', 'Proklouzne');
        if (kids) return status;
        const availableForce = inlineMath(`${number.format(mu * normal)} N`);
        return (
          `${label('Max. friction per finger', 'Max. tření na prst')} ${availableForce} · ` +
          `${label('Required', 'Potřeba')} ${inlineMath(`${number.format(required)} N`)} · ${status}`
        );
      },
    );
  }

  function wrenchLab(panel) {
    const showRadius = panel.dataset.lab === 'quality';
    const contactRadius = 1;
    diagram(
      panel,
      label('Two side contacts', 'Dva boční kontakty'),
      label(
        'An object sketch shows fingers squeezing from both sides and positive force and torque ' +
          'directions. A diamond-shaped region shows achievable ' +
          'vertical force and torque, with a marker for the requested wrench.',
        'Náčrt ukazuje prsty svírající předmět z obou stran a kladné směry síly a momentu. ' +
          'Kosočtverec ukazuje dosažitelnou svislou sílu a moment s bodem označujícím požadované ' +
          'zatížení.',
      ),
      [
        frictionSlider(`${label('Friction', 'Tření')} ${inlineMath('<var>μ</var>')}`),
        {
          name: 'squeeze',
          label: label('Total squeeze', 'Celkové sevření'),
          min: 0.1,
          max: 1,
          step: 0.05,
          value: 1,
          unit: ' N',
        },
        {
          name: 'force',
          label: `${label('Applied', 'Působící')} ${inlineMath('<var>F</var><sub><var>y</var></sub>')}`,
          min: -1,
          max: 1,
          step: 0.05,
          value: 0.3,
          unit: ' N',
        },
        {
          name: 'torque',
          label: `${label('Applied', 'Působící')} ${inlineMath('<var>τ</var>')}`,
          min: -1,
          max: 1,
          step: 0.05,
          value: 0.1,
          unit: ' N·m',
        },
      ],
      (ctx, mu, squeeze, force, torque) => {
        // Equal normal forces (Fx=0), opposite contacts at x=±R:
        // Fy is positive downward; τ is positive counterclockwise.
        // Fy=tL+tR and τ/R=tL−tR; each contact has normal force ≤ squeeze/2.
        // The small object sketch names the quantities; it is not another graph axis.
        dot(ctx, 70, 137, 27, '#c7e4c4');
        line(
          ctx,
          [
            [38, 124],
            [38, 150],
          ],
          muted,
          8,
        );
        line(
          ctx,
          [
            [102, 124],
            [102, 150],
          ],
          muted,
          8,
        );
        arrow(ctx, [9, 137], [28, 0], green, 2);
        arrow(ctx, [131, 137], [-28, 0], green, 2);
        arrow(ctx, [70, 137], [0, 55], blue, 3);
        ctx.beginPath();
        ctx.strokeStyle = orange;
        ctx.lineWidth = 3;
        ctx.arc(70, 137, 33, -0.85, -2.29, true);
        ctx.stroke();
        line(
          ctx,
          [
            [56, 103],
            [48, 112],
            [60, 112],
          ],
          orange,
          3,
        );
        ctx.textAlign = 'left';
        ctx.font = '15px system-ui, sans-serif';
        ctx.fillStyle = blue;
        ctx.fillText('Fᵧ', 78, 196);
        ctx.fillStyle = orange;
        ctx.fillText('τ', 66, 94);
        ctx.fillStyle = ink;
        ctx.textAlign = 'center';
        ctx.fillText(label('Positive directions', 'Kladné směry'), 70, 225, 135);
        ctx.fillStyle = green;
        ctx.fillText(label('Green: squeeze', 'Zelená: sevření'), 70, 246, 135);
        ctx.textAlign = 'left';
        ctx.font = '17px system-ui, sans-serif';
        const position = (forceY, scaledTorque) => [300 + 108 * forceY, 138 - 108 * scaledTorque];
        const demanded = Math.abs(force) + Math.abs(torque) / contactRadius;
        const capacity = mu * squeeze;
        const achievable = demanded <= capacity + 1e-10;
        arrow(ctx, [164, 138], [274, 0], muted, 2);
        arrow(ctx, [300, 251], [0, -231], muted, 2);
        polygon(
          ctx,
          [position(-capacity, 0), position(0, capacity), position(capacity, 0), position(0, -capacity)],
          '#b6d9f1aa',
          blue,
        );
        if (showRadius && capacity > 0) {
          ctx.beginPath();
          ctx.setLineDash([6, 5]);
          ctx.strokeStyle = green;
          ctx.lineWidth = 2;
          ctx.arc(300, 138, (108 * capacity) / Math.SQRT2, 0, 2 * Math.PI);
          ctx.stroke();
          ctx.setLineDash([]);
        }
        for (const tick of [-1, -0.5, 0.5, 1]) {
          const [x] = position(tick, 0);
          const [, y] = position(0, tick);
          line(
            ctx,
            [
              [x, 135],
              [x, 141],
            ],
            muted,
          );
          line(
            ctx,
            [
              [297, y],
              [303, y],
            ],
            muted,
          );
        }
        ctx.fillStyle = ink;
        ctx.fillText('Fᵧ (N)', 452, 144);
        ctx.fillText('τ (N·m)', 316, 29);
        ctx.fillText('0', 283, 158);
        ctx.fillText('1', 405, 159);
        ctx.fillText('1', 280, 36);
        dot(ctx, ...position(force, torque / contactRadius), 9, achievable ? green : orange);
        const status = achievable ? label('Achievable', 'Dosažitelné') : label('Outside GWS', 'Mimo GWS');
        if (!showRadius) return status;
        const radius = inlineMath(`${number.format(capacity / Math.SQRT2)} N`);
        const area = inlineMath(`${number.format(2 * capacity ** 2)} N<sup>2</sup>`);
        return [
          status,
          `${inlineMath('<var>ε</var>')} ${label('quality (slice)', 'kvalita (řez)')} ${radius}`,
          `${label('GWS area (slice)', 'Plocha GWS (řez)')} ${area}`,
        ].join(' · ');
      },
    );
  }

  function postureLab(panel) {
    diagram(
      panel,
      label('Barrett hand · Simplified views', 'Ruka Barrett · Zjednodušené pohledy'),
      label(
        'Three fingers rotate around a ball in the palm. A side view shows one finger bending toward ' +
          'the ball: 0 is open, 1 is closed.',
        'Tři prsty se otáčejí kolem míčku v dlani. Boční pohled ukazuje ohýbání jednoho prstu k ' +
          'míčku: 0 znamená otevřeno, 1 zavřeno.',
      ),
      [
        {
          name: 'spread',
          label: label('Finger spread', 'Roztažení prstů'),
          min: 0,
          max: 1,
          step: 0.01,
          value: 0,
        },
        {
          name: 'flex',
          label: label('Finger flex', 'Ohnutí prstů'),
          min: 0,
          max: 1,
          step: 0.01,
          value: 0,
        },
      ],
      (ctx, spread, flex) => {
        // A planar schematic of coupled flexion, not the Barrett's exact 3D kinematics.
        const opening = 0.3 + spread * (Math.PI - 0.6);
        const bend = flex;
        const flexAngle = -0.2 + bend * (Math.PI / 4 + 0.2);
        const centre = [170, 135];
        const baseAt = (angle) => [centre[0] + 35 * Math.cos(angle), centre[1] + 35 * Math.sin(angle)];
        const leftAngle = -Math.PI / 2 - opening;
        const rightAngle = -Math.PI / 2 + opening;
        const fingerTurn = spread * (Math.PI - 0.3);
        const fingers = [
          { base: baseAt(leftAngle), direction: -Math.PI / 2 - fingerTurn },
          { base: baseAt(rightAngle), direction: -Math.PI / 2 + fingerTurn },
          { base: baseAt(Math.PI / 2), direction: Math.PI / 2 },
        ];
        dot(ctx, ...centre, 43, '#d4e7ef');
        dot(ctx, ...centre, 12, '#a8d69e');
        fingers.forEach(({ base, direction }, i) => {
          const dx = Math.cos(direction);
          const dy = Math.sin(direction);
          // Project the same closing angles shown in the side view toward the palm.
          const proximal = 45 * Math.sin(flexAngle);
          const distal = 38 * Math.sin(flexAngle + (bend * Math.PI) / 2);
          const joint = [base[0] - proximal * dx, base[1] - proximal * dy];
          const tip = [joint[0] - distal * dx, joint[1] - distal * dy];
          line(ctx, [base, joint], i === 2 ? green : blue, 20);
          line(ctx, [joint, tip], i === 2 ? '#0d564d' : '#004681', 12);
          dot(ctx, ...joint, 5, '#ffffff');
          dot(ctx, ...base, 5, ink);
        });
        // A side view makes the out-of-plane closing motion and linked joints visible.
        const proximalAngle = -Math.PI / 2 + flexAngle;
        const distalAngle = proximalAngle + (bend * Math.PI) / 2;
        const sideBase = [390, 180];
        const sideJoint = [sideBase[0] + 45 * Math.cos(proximalAngle), sideBase[1] + 45 * Math.sin(proximalAngle)];
        const sideTip = [sideJoint[0] + 38 * Math.cos(distalAngle), sideJoint[1] + 38 * Math.sin(distalAngle)];
        line(
          ctx,
          [
            [390, 190],
            [465, 190],
          ],
          '#a2b9c9',
          20,
        );
        dot(ctx, 432, 168, 12, '#a8d69e');
        line(ctx, [sideBase, sideJoint], blue, 20);
        line(ctx, [sideJoint, sideTip], '#004681', 12);
        dot(ctx, ...sideBase, 5, ink);
        dot(ctx, ...sideJoint, 5, '#ffffff');
        ctx.textAlign = 'center';
        ctx.fillStyle = ink;
        ctx.font = '15px system-ui, sans-serif';
        ctx.fillText(label('Top view', 'Pohled shora'), 170, 258);
        ctx.fillText(label('Side view', 'Pohled zboku'), 425, 258);
        return '';
      },
    );
  }

  function pickupLab(panel) {
    const gap = label('Clearance', 'Výška nad stolem');
    panel.innerHTML = `
      <div class="lab-title">${label('Hand and table · Side view', 'Ruka a stůl · Pohled zboku')}</div>
      <canvas width="600" height="255" aria-hidden="true"></canvas>
      <div class="controls experiment-controls">
        <label>${label('Hand left / right', 'Ruka vlevo / vpravo')}
          <input type="range" name="offset" min="-8" max="8" value="-5">
          <span class="inline-math" aria-hidden="true"></span>
        </label>
        <label>${label('Lift', 'Zvednutí')}
          <input type="range" name="lift" min="0" max="8" value="0">
          <span class="inline-math" aria-hidden="true"></span>
        </label>
        <button type="button" class="grip-toggle">${label('Close fingers', 'Sevři prsty')}</button>
      </div>
      <output aria-live="polite"></output>`;

    const canvas = panel.querySelector('canvas');
    const ctx = canvas.getContext('2d');
    const offset = panel.querySelector('[name="offset"]');
    const lift = panel.querySelector('[name="lift"]');
    const toggle = panel.querySelector('.grip-toggle');
    const output = panel.querySelector('output');
    let closed = false;
    let held = false;
    let ballX = 0;

    function draw() {
      const height = lift.valueAsNumber;
      const x = offset.valueAsNumber;
      const clearance = held ? height : 0;
      if (held) ballX = x;
      for (const input of [offset, lift]) {
        const value = input.value + ' cm';
        input.nextElementSibling.textContent = value;
        input.setAttribute('aria-valuetext', value);
      }

      const px = (cm) => 300 + 14 * cm;
      const table = 219;
      const radius = 35;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = '#e6cfaa';
      ctx.fillRect(48, table, 505, 19);
      line(
        ctx,
        [
          [48, table],
          [553, table],
        ],
        '#947451',
        3,
      );
      ctx.setLineDash([6, 6]);
      line(
        ctx,
        [
          [53, table - 70],
          [553, table - 70],
        ],
        muted,
      );
      ctx.setLineDash([]);
      ctx.font = '600 19px system-ui, sans-serif';
      ctx.fillStyle = ink;
      ctx.fillText('5 cm', 60, table - 81);

      const center = px(x);
      const y = table - radius - 14 * height;
      const reach = closed ? 40 : 56;
      line(
        ctx,
        [
          [center - reach, y + 9],
          [center - reach, y - 45],
          [center + reach, y - 45],
          [center + reach, y + 9],
        ],
        blue,
        10,
      );
      line(
        ctx,
        [
          [center, y - 45],
          [center, y - 67],
        ],
        blue,
        12,
      );
      dot(ctx, px(ballX), table - radius - 14 * clearance, radius, green);
      dot(ctx, px(ballX) - 9, table - radius - 14 * clearance - 12, 9, '#70baa2');

      const hint = held
        ? clearance >= 5
          ? label('Goal reached! The ball is still held.', 'Cíl splněn! Míček drží v ruce.')
          : label('You have the ball. Lift the hand.', 'Míček držíš. Zvedni ruku.')
        : closed
          ? label('The fingers missed. Open them and try again.', 'Prsty míček minuly. Otevři je a zkus to znovu.')
          : label('Bring the open fingers around the ball.', 'Nastav rozevřené prsty kolem míčku.');
      output.innerHTML = `${hint} ${gap} ${inlineMath(`${clearance} cm`)}.`;
    }

    toggle.addEventListener('click', () => {
      closed = !closed;
      held = closed && lift.valueAsNumber === 0 && Math.abs(offset.valueAsNumber - ballX) <= 1;
      toggle.textContent = closed ? label('Open fingers', 'Otevři prsty') : label('Close fingers', 'Sevři prsty');
      draw();
    });
    offset.addEventListener('input', draw);
    lift.addEventListener('input', draw);
    draw();
  }

  function hingedPickupLab(panel) {
    const description = label(
      'A hinged gripper closes around a ball above a table.',
      'Kloubové chapadlo se zavírá kolem míčku nad stolem.',
    );
    panel.innerHTML = `
      <div class="lab-title">${label('Hinged gripper · Side view', 'Kloubové chapadlo · Pohled zboku')}</div>
      <canvas width="600" height="255" role="img" aria-label="${description}"></canvas>
      <div class="controls experiment-controls">
        <label>${label('Hand left / right', 'Ruka vlevo / vpravo')}
          <input type="range" name="offset" min="-8" max="8" value="0">
          <span class="inline-math" aria-hidden="true"></span>
        </label>
        <label>${label('Hand height', 'Výška ruky')}
          <input type="range" name="height" min="-2" max="8" value="0">
          <span class="inline-math" aria-hidden="true"></span>
        </label>
        <label>${label('Finger closure', 'Sevření prstů')}
          <input type="range" name="closure" min="0" max="100" value="0">
          <span class="inline-math" aria-hidden="true"></span>
        </label>
        <button type="button" class="auto-close">${label('Auto close', 'Automaticky sevřít')}</button>
      </div>
      <output aria-live="polite"></output>`;

    const ctx = panel.querySelector('canvas').getContext('2d');
    const offset = panel.querySelector('[name="offset"]');
    const heightInput = panel.querySelector('[name="height"]');
    const closureInput = panel.querySelector('[name="closure"]');
    const autoClose = panel.querySelector('.auto-close');
    const output = panel.querySelector('output');
    const table = 219;
    const radius = 35;
    const fingerLength = 86;
    const hingeOffset = 72;
    const fingerRadius = 6;
    const px = (cm) => 300 + 14 * cm;
    let height = 0;
    let closure = 0;
    let handOffset = 0;
    let ballX = 0;
    let held = false;
    let graspHeight = 0;
    let blocked = false;
    let autoFrame = null;

    function tip(centre, y, side, amount) {
      const angle = -1.05 + (1.5 * amount) / 100;
      return [
        centre + side * (hingeOffset - fingerLength * Math.sin(angle)),
        y - 55 + fingerLength * Math.cos(angle),
      ];
    }

    function hitsTable(nextHeight, amount) {
      const y = table - radius - 14 * nextHeight;
      return tip(0, y, 1, amount)[1] + fingerRadius > table;
    }

    function ballDistances(amount, nextOffset = handOffset, nextHeight = height) {
      const centre = px(nextOffset);
      const y = table - radius - 14 * nextHeight;
      const ball = [px(ballX), table - radius];
      return [-1, 1].map((side) => {
        const start = [centre + side * hingeOffset, y - 55];
        const end = tip(centre, y, side, amount);
        const dx = end[0] - start[0];
        const dy = end[1] - start[1];
        const projection = ((ball[0] - start[0]) * dx + (ball[1] - start[1]) * dy) / (dx * dx + dy * dy);
        const t = Math.max(0, Math.min(1, projection));
        return Math.hypot(ball[0] - start[0] - t * dx, ball[1] - start[1] - t * dy);
      });
    }

    function draw() {
      const centre = px(offset.valueAsNumber);
      const y = table - radius - 14 * height;
      if (held) ballX = offset.valueAsNumber;
      const clearance = held ? Math.max(0, height - graspHeight) : 0;
      for (const [input, unit] of [
        [offset, ' cm'],
        [heightInput, ' cm'],
        [closureInput, '%'],
      ]) {
        const value = input.value + unit;
        input.nextElementSibling.textContent = value;
        input.setAttribute('aria-valuetext', value);
      }
      ctx.clearRect(0, 0, 600, 255);
      ctx.fillStyle = '#e6cfaa';
      ctx.fillRect(48, table, 505, 19);
      line(
        ctx,
        [
          [48, table],
          [553, table],
        ],
        '#947451',
        3,
      );
      ctx.setLineDash([6, 6]);
      line(
        ctx,
        [
          [53, table - 70],
          [553, table - 70],
        ],
        muted,
      );
      ctx.setLineDash([]);
      ctx.font = '600 19px system-ui, sans-serif';
      ctx.fillStyle = ink;
      ctx.fillText('5 cm', 60, table - 81);
      dot(ctx, px(ballX), table - radius - 14 * clearance, radius, green);
      dot(ctx, px(ballX) - 9, table - radius - 14 * clearance - 12, 9, '#70baa2');
      line(
        ctx,
        [
          [centre - hingeOffset, y - 55],
          [centre + hingeOffset, y - 55],
        ],
        blue,
        12,
      );
      line(
        ctx,
        [
          [centre, y - 55],
          [centre, y - 74],
        ],
        blue,
        12,
      );
      for (const side of [-1, 1]) {
        const hinge = [centre + side * hingeOffset, y - 55];
        line(ctx, [hinge, tip(centre, y, side, closure)], blue, fingerRadius * 2);
        dot(ctx, ...hinge, 5, ink);
      }
      const hint = held
        ? label('The ball is held. Raise the hand to lift it.', 'Míček je uchopen. Zvednutím ruky jej zdvihnete.')
        : blocked === 'table'
          ? label(
              'The fingertips hit the table. Raise the hand before closing further.',
              'Konečky prstů narážejí do stolu. Před dalším sevřením zvedněte ruku.',
            )
          : blocked === 'ball'
            ? label(
                'A finger hit the ball. Open and align the hand to grasp it.',
                'Prst narazil do míčku. Otevřete a srovnejte ruku, abyste jej uchopili.',
              )
            : label(
                'Align the hand and close the fingers around the ball.',
                'Srovnejte ruku a sevřete prsty kolem míčku.',
              );
      output.innerHTML = `${hint} ${label('Ball clearance', 'Výška míčku')} ${inlineMath(`${clearance} cm`)}.`;
    }

    function setClosure(target) {
      const direction = Math.sign(target - closure);
      blocked = false;
      if (direction < 0 && held) held = false;
      while (closure !== target) {
        const next = closure + direction;
        if (hitsTable(height, next)) {
          blocked = 'table';
          break;
        }
        if (direction > 0) {
          if (held) {
            blocked = 'ball';
            break;
          }
          const distances = ballDistances(next);
          if (distances.some((distance) => distance <= radius + fingerRadius)) {
            if (distances.every((distance) => distance <= radius + fingerRadius + 1.5)) {
              held = true;
              graspHeight = height;
            } else {
              blocked = 'ball';
            }
            break;
          }
        }
        closure = next;
      }
      closureInput.value = String(closure);
      draw();
    }

    function stopAutoClose() {
      if (autoFrame !== null) cancelAnimationFrame(autoFrame);
      autoFrame = null;
      autoClose.disabled = false;
    }

    autoClose.addEventListener('click', () => {
      if (autoFrame !== null || closure === 100 || held) return;
      const start = closure;
      let startTime;
      autoClose.disabled = true;
      function step(time) {
        if (startTime === undefined) startTime = time;
        const target = Math.min(100, start + Math.floor((time - startTime) * 0.07));
        setClosure(target);
        if (blocked || held || closure === 100) {
          stopAutoClose();
        } else {
          autoFrame = requestAnimationFrame(step);
        }
      }
      autoFrame = requestAnimationFrame(step);
    });
    closureInput.addEventListener('input', () => {
      stopAutoClose();
      setClosure(closureInput.valueAsNumber);
    });
    heightInput.addEventListener('input', () => {
      stopAutoClose();
      const target = heightInput.valueAsNumber;
      const direction = Math.sign(target - height);
      blocked = false;
      while (height !== target) {
        const next = height + direction;
        if (hitsTable(next, closure)) {
          blocked = 'table';
          break;
        }
        if (
          !held &&
          ballDistances(closure, handOffset, next).some((distance) => distance < radius + fingerRadius)
        ) {
          blocked = 'ball';
          break;
        }
        height = next;
      }
      heightInput.value = String(height);
      draw();
    });
    offset.addEventListener('input', () => {
      stopAutoClose();
      const target = offset.valueAsNumber;
      const direction = Math.sign(target - handOffset);
      blocked = false;
      while (handOffset !== target) {
        const next = handOffset + direction;
        if (!held && ballDistances(closure, next).some((distance) => distance < radius + fingerRadius)) {
          blocked = 'ball';
          break;
        }
        handOffset = next;
      }
      offset.value = String(handOffset);
      draw();
    });
    draw();
  }

  const labs = {
    contact: contactLab,
    friction: frictionLab,
    wrench: wrenchLab,
    quality: wrenchLab,
    posture: postureLab,
    pickup: pickupLab,
    'hinged-pickup': hingedPickupLab,
  };
  document.querySelectorAll('[data-lab]').forEach((panel) => labs[panel.dataset.lab](panel));
})();
