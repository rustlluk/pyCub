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
        <span>${slider.label}</span>
        <input type="range" name="${slider.name}" min="${slider.min}" max="${slider.max}" step="${slider.step}" value="${slider.value}">
        <span class="value" aria-hidden="true"></span>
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
        input.nextElementSibling.textContent = formatted + unit;
        input.setAttribute('aria-valuetext', formatted + unit);
        return value;
      });
      ctx.clearRect(0, 0, 600, 270);
      ctx.font = '17px system-ui, sans-serif';
      ctx.textAlign = 'left';
      output.textContent = draw(ctx, ...values);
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

  function frictionLab(panel) {
    const gravity = 0.1 * 9.81;
    const required = gravity / 2;

    diagram(
      panel,
      kids
        ? label('Two fingers and a ball', 'Dva prsty a míček')
        : label('Static model · Object mass 0.10 kg', 'Statický model · Hmotnost předmětu 0,10 kg'),
      label(
        ('Opposing fingers on a ball. Shaded wedges show the friction cones and arrows show the required ' +
          'forces.'),
        'Prsty svírají míček z obou stran. Vybarvené oblasti ukazují třecí kužely, šipky požadované síly.',
      ),
      [
        frictionSlider(kids ? label('Friction', 'Tření') : label('Friction μ', 'Tření μ')),
        {
          name: 'normal',
          label: kids ? label('Squeeze', 'Sevření') : label('Squeeze per finger', 'Sevření na prst'),
          min: 0.25,
          max: 3,
          step: 0.05,
          value: 1.25,
          unit: ' N',
        },
      ],
      (ctx, mu, normal) => {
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
              [contact, y],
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
        arrow(ctx, [300, y], [0, 52], ink);
        ctx.fillStyle = ink;
        ctx.textAlign = 'center';
        ctx.fillText(kids ? label('Weight', 'Tíha') : 'mg', 300, 225);
        const status = supported ? label('Holds', 'Drží') : label('Would slip', 'Proklouzne');
        if (kids) return status;
        return (
          `${label('Max. friction per finger', 'Max. tření na prst')} ${number.format(mu * normal)} N · ` +
          `${label('Required', 'Potřeba')} ${number.format(required)} N · ${status}`
        );
      },
    );
  }

  function wrenchLab(panel) {
    const showRadius = panel.dataset.lab === 'quality';
    diagram(
      panel,
      label('Planar slice · Fₓ = 0 · Total normal force ≤ 1 N', 'Rovinný řez · Fₓ = 0 · Součet normálových sil ≤ 1 N'),
      label(
        ('A diamond-shaped region of achievable upward force and scaled torque, with a marker for the ' +
          'requested wrench.'),
        'Kosočtverec dosažitelné svislé síly a přepočteného momentu s bodem označujícím požadované zatížení.',
      ),
      [
        frictionSlider(label('Friction μ', 'Tření μ')),
        {
          name: 'force',
          label: label('Requested Fᵧ', 'Požadovaná Fᵧ'),
          min: 0,
          max: 1,
          step: 0.05,
          value: 0.3,
          unit: ' N',
        },
        {
          name: 'torque',
          label: label('Requested τ/R', 'Požadovaný τ/R'),
          min: -1,
          max: 1,
          step: 0.05,
          value: 0.1,
          unit: ' N',
        },
      ],
      (ctx, mu, force, torque) => {
        // Equal normal forces (Fx=0), opposite contacts at x=±R:
        // Fy=tL+tR and τ/R=tR−tL, with |tL|,|tR| ≤ μ/2 newtons.
        const position = (forceY, scaledTorque) => [300 + 108 * forceY, 138 - 108 * scaledTorque];
        const demanded = Math.abs(force) + Math.abs(torque);
        const achievable = demanded <= mu + 1e-10;
        arrow(ctx, [164, 138], [274, 0], muted, 2);
        arrow(ctx, [300, 251], [0, -231], muted, 2);
        polygon(ctx, [position(-mu, 0), position(0, mu), position(mu, 0), position(0, -mu)], '#b6d9f1aa', blue);
        if (showRadius && mu > 0) {
          ctx.beginPath();
          ctx.setLineDash([6, 5]);
          ctx.strokeStyle = green;
          ctx.lineWidth = 2;
          ctx.arc(300, 138, (108 * mu) / Math.SQRT2, 0, 2 * Math.PI);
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
        ctx.fillText('τ/R (N)', 316, 29);
        ctx.fillText('0', 283, 158);
        ctx.fillText('1', 405, 159);
        ctx.fillText('1', 280, 36);
        dot(ctx, ...position(force, torque), 9, achievable ? green : orange);
        const status = achievable ? label('Achievable', 'Dosažitelné') : label('Outside GWS', 'Mimo GWS');
        const radius = showRadius
          ? ` · ${label('Slice radius', 'Poloměr v řezu')} ${number.format(mu / Math.SQRT2)} N`
          : '';
        return `|Fᵧ| + |τ/R| = ${number.format(demanded)} N · ${label('Limit', 'Limit')} ${number.format(
          mu,
        )} N · ${status}${radius}`;
      },
    );
  }

  function postureLab(panel) {
    const names = [
      label('Index', 'Ukazovák'),
      label('Middle', 'Prostředník'),
      label('Ring', 'Prsteník'),
      label('Little', 'Malík'),
    ];

    diagram(
      panel,
      label('Illustrative hand model · Four flexion angles', 'Ilustrační model ruky · Čtyři úhly ohnutí'),
      label(
        'Four bars show joint angles resulting from a shared flexion and an outer-finger bias.',
        'Čtyři pruhy ukazují kloubové úhly při společném ohnutí a přidaném ohnutí vnějších prstů.',
      ),
      [
        {
          name: 'flex',
          label: label('a₁ Common flex', 'a₁ Společné ohnutí'),
          min: -20,
          max: 50,
          step: 2,
          value: 10,
          unit: '°',
        },
        {
          name: 'bias',
          label: label('a₂ Outer-finger bias', 'a₂ Ohnutí vnějších prstů'),
          min: -30,
          max: 30,
          step: 2,
          value: 0,
          unit: '°',
        },
      ],
      (ctx, flex, bias) => {
        // Orthonormal directions: e1=(1,1,1,1)/2; e2=(-1,-1,1,1)/2.
        const angles = [-1, -1, 1, 1].map((sign) => 35 + (flex + sign * bias) / 2);
        const left = 161;
        const width = 335;
        for (const tick of [0, 30, 60, 90]) {
          const x = left + (width * tick) / 90;
          line(
            ctx,
            [
              [x, 29],
              [x, 230],
            ],
            '#c9dae5',
            1,
          );
          ctx.fillStyle = ink;
          ctx.textAlign = 'center';
          ctx.fillText(`${tick}°`, x, 254);
        }

        angles.forEach((angle, i) => {
          const y = 49 + 51 * i;
          const end = left + (width * angle) / 90;
          ctx.fillStyle = ink;
          ctx.textAlign = 'right';
          ctx.fillText(names[i], left - 18, y + 6);
          line(
            ctx,
            [
              [left, y],
              [end, y],
            ],
            i < 2 ? blue : green,
            14,
          );
          ctx.fillStyle = ink;
          ctx.textAlign = 'left';
          ctx.fillText(`${angle}°`, end + 16, y + 6);
        });

        return angles.map((angle, i) => `${names[i]} ${angle}°`).join(' · ');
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
          <input type="range" name="offset" min="-8" max="8" value="-5"><span aria-hidden="true"></span>
        </label>
        <label>${label('Lift', 'Zvednutí')}
          <input type="range" name="lift" min="0" max="8" value="0"><span aria-hidden="true"></span>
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
      output.textContent = `${hint} ${gap} ${clearance} cm.`;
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

  const labs = { friction: frictionLab, wrench: wrenchLab, quality: wrenchLab, posture: postureLab, pickup: pickupLab };
  document.querySelectorAll('[data-lab]').forEach((panel) => labs[panel.dataset.lab](panel));
})();
