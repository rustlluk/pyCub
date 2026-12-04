// All diagram coordinates are computed from the same 10 cm + 10 cm model.
const kids = document.body.classList.contains('kids');
const cs = document.documentElement.lang === 'cs';
const tr = (en, cz) => (cs ? cz : en);
const number = new Intl.NumberFormat(cs ? 'cs' : 'en', { minimumFractionDigits: 1, maximumFractionDigits: 1 });
const decimal = (value) => number.format(value).replace('-', '−');
const angleLabel = (angle) => String(Math.round(angle)).replace('-', '−') + '°';
const coords = (x, y) => (cs ? `(${x}; ${y})` : `(${x}, ${y})`);
const blue = '#0065bd';
const orange = '#c75a16';
const radians = (degrees) => (degrees * Math.PI) / 180;
const degrees = (angle) => (angle * 180) / Math.PI;
const polar = (origin, length, angle) => [
  origin[0] + length * Math.cos(angle),
  origin[1] - length * Math.sin(angle),
];
function line(a, b, color, width, extra = '') {
  return `<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}"
    stroke="${color}" stroke-width="${width}" stroke-linecap="round" ${extra}/>`;
}
function dot(point, radius, fill, stroke) {
  return `<circle cx="${point[0]}" cy="${point[1]}" r="${radius}" fill="${fill}" stroke="${stroke}" stroke-width="3"/>`;
}
function setup(el, label) {
  el.innerHTML = `<div class="lab-title">${label}</div>
    <svg role="img" viewBox="0 0 440 330"></svg>
    <div class="controls"></div>
    <output aria-live="polite"></output>`;
  return [el.querySelector('svg'), el.querySelector('.controls'), el.querySelector('output')];
}
function angleArc(center, radius, from, to, color) {
  if (from === to) return '';
  const start = polar(center, radius, radians(from));
  const end = polar(center, radius, radians(to));
  return `<path d="M${start.join(',')} A${radius},${radius} 0 0 ${to < from ? 1 : 0} ${end.join(
    ',',
  )}" fill="none" stroke="${color}" stroke-width="2"/>`;
}
function projectionTriangle(start, end, angle, color) {
  const corner = [end[0], start[1]];
  const run = end[0] - start[0],
    rise = end[1] - start[1];
  const dash = 'stroke-dasharray="4 4"';
  const radius = 26;
  const markerSize = Math.min(7, Math.abs(run) / 2, Math.abs(rise) / 2);
  const points = [start, corner, end].map((point) => point.join(',')).join(' ');
  let markup =
    `<polygon points="${points}" fill="${color}" fill-opacity=".12"/>` +
    line(start, corner, color, 2, dash) +
    line(corner, end, color, 2, dash);
  if (markerSize >= 2) {
    const dx = -Math.sign(run) * markerSize,
      dy = Math.sign(rise) * markerSize;
    markup += `<path d="M${corner[0] + dx},${
      corner[1]
    } v${dy} h${-dx}" fill="none" stroke="${color}" stroke-width="1.5"/>`;
  }
  if (angle !== 0) {
    markup +=
      line(start, [start[0] + radius + 10, start[1]], color, 2, dash) + angleArc(start, radius, 0, angle, color);
  }
  return markup;
}
function projectionReadout(x, color, rows) {
  return (
    line([x, 277], [x + 14, 277], color, 4) +
    rows.map((row, i) => `<text x="${i === 0 ? x + 23 : x}" y="${282 + 20 * i}">${row}</text>`).join('')
  );
}
function projectionComponents(start, end, subscript, color, labels) {
  const [dx, dy] = [end[0] - start[0], end[1] - start[1]];
  const corner = [end[0], start[1]];
  const components = [
    { axis: 'x', origin: start, offset: [dx, 0], outside: [0, dy > 0 ? -1 : 1] },
    { axis: 'y', origin: corner, offset: [0, dy], outside: [dx < 0 ? -1 : 1, 0] },
  ];
  let markup = '';
  for (const {
    axis,
    origin: [x, y],
    offset: [run, rise],
    outside: [ox, oy],
  } of components) {
    const length = Math.hypot(run, rise);
    if (length < 0.01) continue;

    // Keep each label beside its projection and stagger it if its neighbour is close.
    const position = (fraction, gap) => [x + fraction * run + gap * ox, y + fraction * rise + gap * oy];
    const gap = axis === 'x' ? 17 : 23;
    const candidates = [
      position(0.5, gap),
      position(0.25, gap),
      position(0.75, gap),
      position(0.5, gap + 20),
      position(0.5, -gap),
      position(0.5, gap + 40),
      position(0.5, -gap - 20),
    ];
    const [labelX, labelY] =
      candidates.find(([px, py]) =>
        labels.every(([lx, ly]) => Math.abs(px - lx) >= 31 || Math.abs(py - ly) >= 18),
      ) ?? candidates[0];
    labels.push([labelX, labelY]);
    markup += `<text class="fk-component" x="${labelX}" y="${labelY}" text-anchor="middle" dominant-baseline="central"
      style="fill:${color};font-weight:600" stroke="#f6fafb" stroke-width="3"
      paint-order="stroke">Δ${axis}${subscript}</text>`;

    if (length >= 16) {
      const [ux, uy] = [run / length, rise / length];
      const [tipX, tipY] = [x + 0.6 * run, y + 0.6 * rise];
      const [backX, backY] = [tipX - 7 * ux, tipY - 7 * uy];
      markup += `<path d="M${backX - 4 * uy},${backY + 4 * ux} L${tipX},${tipY} ${backX + 4 * uy},${backY - 4 * ux}"
        fill="none" stroke="${color}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/>`;
    }
  }
  return markup;
}
function armLinks(base, joint, tip) {
  return (
    line(base, joint, blue, 14) +
    line(joint, tip, orange, 11) +
    dot(base, 10, '#e7f5ff', blue) +
    dot(joint, 8, 'white', blue) +
    dot(tip, 6, 'white', '#192d3e')
  );
}
function inverseConstruction(x, y, shoulder, elbow, length) {
  const base = [33, 171],
    reference = [253, 171],
    scale = 6;
  const violet = '#7049a0',
    dash = 'stroke-dasharray="5 4"';
  const joint = polar(base, length * scale, radians(shoulder));
  const target = [base[0] + x * scale, base[1] - y * scale];
  const referenceJoint = [reference[0] + length * scale, reference[1]];
  const referenceTip = polar(referenceJoint, length * scale, radians(elbow));
  const alpha = degrees(Math.atan2(y, x));
  const beta = degrees(Math.atan2(reference[1] - referenceTip[1], referenceTip[0] - reference[0]));
  const interior = 180 - Math.abs(elbow);
  const incoming = shoulder + 180;
  const leftTitle = tr('Arm at the target', 'Paže v cíli');
  const rightTitle = tr('Upper arm along x', 'Nadloktí podél osy x');
  const leftRows = [
    `L₁ = L₂ = ${length} cm`,
    `r = ${decimal(Math.hypot(x, y))} cm · α = ${angleLabel(alpha)}`,
    `180° − |q₂| = ${angleLabel(interior)}`,
  ];
  const rightRows = [
    'x₀ = L₁ + L₂ cos q₂',
    'y₀ = L₂ sin q₂',
    `β = ${angleLabel(beta)} · q₁ = α − β = ${angleLabel(shoulder)}`,
  ];
  const points = [base, joint, target].map((point) => point.join(',')).join(' ');
  const axes = [base, reference]
    .map(
      ([ox, oy]) => `<path d="M${ox - 18} ${oy} h186 m-5 -3 l5 3 -5 3 M${ox} ${oy + 79} v-173 m-3 5 l3 -5 3 5"
      fill="none" stroke="#a1b5bf"/>
    <text x="${ox + 166}" y="${oy + 16}">x</text><text x="${ox + 8}" y="${oy - 88}">y</text>`,
    )
    .join('');
  const textRows = (rows, left) =>
    rows.map((row, i) => `<text x="${left}" y="${268 + 20 * i}">${row}</text>`).join('');
  const directionLabel = (origin, angle, symbol) => {
    const [labelX, labelY] = polar(origin, 37, radians(angle / 2));
    return `<text x="${labelX}" y="${labelY - 5 * Math.sign(angle)}" text-anchor="middle" dominant-baseline="central"
      style="fill:${violet};font-weight:600" stroke="#f6fafb" stroke-width="3" paint-order="stroke">${symbol}</text>`;
  };
  const xLabelY = reference[1] + (beta > 0 ? 20 : -10);
  const radiusLabel = [base[0] + 0.78 * x * scale - 6, base[1] - 0.78 * y * scale + (elbow > 0 ? -9 : 15)];
  const plot = `<g class="ik-triangles">
    <text x="16" y="46" font-weight="bold">${leftTitle}</text>
    <text x="236" y="46" font-weight="bold">${rightTitle}</text>
    ${line([220, 37], [220, 313], '#c5d5df', 1)}
    ${axes}
    <polygon points="${points}" fill="${violet}" fill-opacity=".12"/>
    ${line(base, target, violet, 2.5, dash)}
    ${angleArc(base, 27, 0, alpha, violet)}
    ${angleArc(joint, 22, incoming, incoming - Math.sign(elbow) * interior, violet)}
    ${dot(target, 13, '#fdc9bb', '#aa3618')}${armLinks(base, joint, target)}
    ${directionLabel(base, alpha, 'α')}
    <text x="${radiusLabel[0]}" y="${radiusLabel[1]}">r</text>
    ${projectionTriangle(reference, referenceTip, beta, violet)}
    ${line(reference, referenceTip, violet, 2.5, dash)}
    ${armLinks(reference, referenceJoint, referenceTip)}
    ${directionLabel(reference, beta, 'β')}
    <text x="${(reference[0] + referenceTip[0]) / 2}" y="${xLabelY}">x₀</text>
    <text x="${referenceTip[0] + 13}" y="${(reference[1] + referenceTip[1]) / 2 + 5}">y₀</text>
    ${textRows(leftRows, 16)}${textRows(rightRows, 236)}
  </g>`;
  return { plot, measurements: [leftTitle, ...leftRows, rightTitle, ...rightRows] };
}
function armLab(el, inverse) {
  const [svg, controls, output] = setup(
    el,
    inverse ? tr('Choose a target', 'Vyber cíl') : tr('Two-link arm', 'Dvoučlánková paže'),
  );
  // Angles increase counterclockwise. +x is right and +y is up.
  const base = [161, 184],
    scale = 8,
    length = 10;
  const hasTriangles = el.dataset.lab.endsWith('-triangles');
  let shoulder = 0,
    elbow = 90,
    branch = 1,
    selected = 0;
  let showTriangles = false;
  const targets = [
    [10, 10],
    [15, 4],
    [25, 0],
  ];
  const sliders = [];
  const choices = [];
  let flip;
  if (inverse) {
    [tr('Near', 'Blízko'), tr('Across', 'Stranou'), tr('Far away', 'Daleko')].forEach((label, index) => {
      const button = document.createElement('button');
      button.textContent = label;
      button.onclick = () => {
        selected = index;
        draw();
      };
      controls.append(button);
      choices.push(button);
    });
    flip = document.createElement('button');
    flip.textContent = tr('Flip elbow', 'Otočit loket');
    flip.onclick = () => {
      branch *= -1;
      draw();
    };
    controls.append(flip);
  } else {
    for (const [label, min, max, val] of [
      [tr('Shoulder', 'Rameno'), 0, 90, hasTriangles ? 30 : 0],
      [tr('Elbow', 'Loket'), -90, 90, hasTriangles ? 30 : 90],
    ]) {
      const wrapper = document.createElement('label');
      wrapper.innerHTML = `<span>${label}</span><input aria-label="${label} (${tr(
        'angle in degrees',
        'úhel ve stupních',
      )})" type="range" min="${min}" max="${max}" value="${val}"><span class="inline-math"></span>`;
      const input = wrapper.querySelector('input');
      input.oninput = draw;
      controls.append(wrapper);
      sliders.push(input);
    }
  }
  if (hasTriangles) {
    const toggle = document.createElement('button');
    toggle.type = 'button';
    toggle.textContent = inverse
      ? tr('Show triangles', 'Zobrazit trojúhelníky')
      : tr('Show triangles and measurements', 'Zobrazit trojúhelníky a hodnoty');
    toggle.setAttribute('aria-pressed', 'false');
    toggle.onclick = () => {
      showTriangles = !showTriangles;
      toggle.setAttribute('aria-pressed', String(showTriangles));
      draw();
    };
    controls.append(toggle);
  }
  function draw() {
    const [x, y] = targets[selected];
    const cosElbow = (x * x + y * y - 200) / 200;
    const reachable = !inverse || Math.abs(cosElbow) <= 1;
    if (inverse) {
      // For an unreachable target, illustrate a fully extended arm toward it.
      const bend = reachable ? branch * Math.acos(cosElbow) : 0;
      elbow = degrees(bend);
      shoulder = degrees(Math.atan2(y, x) - Math.atan2(Math.sin(bend), 1 + Math.cos(bend)));
      choices.forEach((button, i) => button.setAttribute('aria-pressed', String(i === selected)));
      flip.disabled = !reachable;
    } else {
      [shoulder, elbow] = sliders.map((input) => Number(input.value));
      sliders.forEach((input) => {
        input.nextElementSibling.textContent = angleLabel(input.valueAsNumber);
      });
    }
    const forearm = shoulder + elbow;
    const joint = polar(base, length * scale, radians(shoulder));
    const tip = polar(joint, length * scale, radians(forearm));
    const target = [base[0] + x * scale, base[1] - y * scale];
    const axisStart = showTriangles && !inverse ? 269 : 304;
    let plot = `<path d="M 20 184 H 411 m -5 -3 l 5 3 -5 3 M 161 ${axisStart} V 13 m -3 5 l 3 -5 3 5"
      fill="none" stroke="#a1b5bf"/>
      <text x="410" y="202">x</text><text x="174" y="23">y</text>`;
    const measurements = [];
    let components = '';
    if (showTriangles && !inverse) {
      const links = [
        {
          start: base,
          end: joint,
          angle: shoulder,
          color: blue,
          subscript: '₁',
          x: 20,
          angles: `q₁ = ${angleLabel(shoulder)}`,
        },
        {
          start: joint,
          end: tip,
          angle: forearm,
          color: orange,
          subscript: '₂',
          x: 232,
          angles: `q₂ = ${angleLabel(elbow)} · q₁ + q₂ = ${angleLabel(forearm)}`,
        },
      ];
      const cm = (pixels) => decimal(Math.abs(pixels) < 0.05 * scale ? 0 : pixels / scale);
      const labels = [];
      plot += '<g class="fk-triangles">';
      for (const { start, end, angle, color, subscript, x, angles } of links) {
        const dx = cm(end[0] - start[0]),
          dy = cm(start[1] - end[1]);
        const rows = [
          `L${subscript} = ${length} cm`,
          angles,
          `${coords('Δx' + subscript, 'Δy' + subscript)} = ${coords(dx, dy)} cm`,
        ];
        measurements.push(rows.join('. '));
        plot += projectionTriangle(start, end, angle, color) + projectionReadout(x, color, rows);
        components += projectionComponents(start, end, subscript, color, labels);
      }
      plot += '</g>';
    }
    if (inverse) plot += dot(target, 13, '#fdc9bb', '#aa3618');
    plot += armLinks(base, joint, tip) + components;
    if (showTriangles && inverse && reachable) {
      const construction = inverseConstruction(x, y, shoulder, elbow, length);
      plot = construction.plot;
      measurements.push(...construction.measurements);
    }
    svg.innerHTML = plot;
    const cmX = decimal((tip[0] - base[0]) / scale);
    const cmY = decimal((base[1] - tip[1]) / scale);
    const shoulderText = angleLabel(shoulder);
    const elbowText = angleLabel(elbow);
    const pose = `${tr('Shoulder', 'Rameno')} ${inlineMath(shoulderText)} · ` +
      `${tr('Elbow', 'Loket')} ${inlineMath(elbowText)}`;
    let message = `${tr('Hand', 'Ruka')} ${inlineMath(`${coords(cmX, cmY)} cm`)}`;
    if (inverse) {
      message = reachable
        ? kids
          ? tr('The hand touches the ball!', 'Ruka se dotýká míčku!')
          : `${tr('Target', 'Cíl')} ${inlineMath(`${coords(x, y)} cm`)} · ${pose}`
        : kids
          ? tr('Fully stretched! The ball is still too far.', 'Ruka je úplně natažená! Míček je pořád moc daleko.')
          : tr(
              `Target ${inlineMath('(25, 0) cm')} · Fully extended, ${inlineMath('5 cm')} short`,
              `Cíl ${inlineMath('(25; 0) cm')} · Při plném natažení chybí ${inlineMath('5 cm')}`,
            );
      if (showTriangles && !reachable)
        message += tr(
          '. The three sides cannot form a triangle.',
          '. Tyto tři strany nemohou vytvořit trojúhelník.',
        );
    }
    output.innerHTML = message;
    svg.setAttribute(
      'aria-label',
      [
        `${tr('Shoulder', 'Rameno')} ${shoulderText} · ${tr('Elbow', 'Loket')} ${elbowText}`,
        `${tr('Hand', 'Ruka')} ${coords(cmX, cmY)} cm`,
        inverse ? output.textContent : '',
        ...measurements,
      ]
        .filter(Boolean)
        .join('. '),
    );
  }
  draw();
}
function feedbackLab(el) {
  const [svg, controls, output] = setup(
    el,
    kids
      ? tr('Aim for the flag', 'Zamiř na vlajku')
      : tr('Joint feedback simulator', 'Zpětnovazební řízení kloubu'),
  );
  const targetAngle = 60,
    base = [125, 245];
  let angle = 0;
  for (const [label, change] of [
    [
      tr('Take a step', 'Udělat krok'),
      () => {
        angle += 0.5 * (targetAngle - angle);
      },
    ],
    [
      tr('Give it a nudge', 'Šťouchnout'),
      () => {
        angle = Math.max(-20, angle - 20);
      },
    ],
    [
      tr('Reset', 'Začít znovu'),
      () => {
        angle = 0;
      },
    ],
  ]) {
    const button = document.createElement('button');
    button.textContent = label;
    button.onclick = () => {
      change();
      draw();
    };
    controls.append(button);
  }
  function draw() {
    const goal = polar(base, 172, radians(targetAngle));
    const tip = polar(base, 172, radians(angle));
    svg.innerHTML =
      line(base, goal, '#647b90', 2, 'stroke-dasharray="5 6"') +
      `<path d="M${goal[0]} ${goal[1]} v-34 l28 8 -28 10" stroke="#98431d" fill="#ffc46d"/>` +
      line(base, tip, blue, 14) +
      dot(base, 11, 'white', blue) +
      dot(tip, 7, 'white', blue);
    const errorAngle = inlineMath(`${number.format(targetAngle - angle)}°`);
    output.innerHTML = kids
      ? targetAngle - angle < 1
        ? tr('Within one degree of the flag!', 'Do směru k vlajce chybí méně než jeden stupeň!')
        : tr(
            `Still ${errorAngle} to turn.`,
            `Zbývá otočit o ${errorAngle}.`,
          )
      : [
          `${tr('Reference', 'Cíl')} ${inlineMath('60°')}`,
          `${tr('Measured', 'Naměřeno')} ${inlineMath(`${number.format(angle)}°`)}`,
          `${tr('Error', 'Odchylka')} ${errorAngle}`,
        ].join(' · ');
    svg.setAttribute('aria-label', tr('Joint aiming for a flag. ', 'Paže míří k vlajce. ') + output.textContent);
  }
  draw();
}
function jogLab(el) {
  const [svg, controls, output] = setup(el, tr('Elbow practice', 'Trénink s loktem'));
  const base = [70, 242],
    elbow = [210, 242];
  const goalAngle = 65;
  const goal = polar(elbow, 155, radians(goalAngle));
  let angle = 45;
  let step = 15;

  const stepLabel = document.createElement('label');
  stepLabel.textContent = tr('Step', 'Krok');
  const select = document.createElement('select');
  for (const size of [5, 15, 30]) select.add(new Option(size + '°', size));
  select.value = step;
  select.onchange = () => {
    step = Number(select.value);
  };
  stepLabel.append(select);
  controls.append(stepLabel);
  for (const [label, direction] of [
    [tr('Bend', 'Ohnout'), 1],
    [tr('Straighten', 'Natáhnout'), -1],
  ]) {
    const button = document.createElement('button');
    button.textContent = label;
    button.onclick = () => {
      angle = Math.min(120, Math.max(0, angle + direction * step));
      draw();
    };
    controls.append(button);
  }
  function draw() {
    const tip = polar(elbow, 155, radians(angle));
    svg.innerHTML =
      line(base, elbow, blue, 14) +
      line(elbow, tip, orange, 11) +
      dot(base, 10, 'white', blue) +
      dot(elbow, 8, 'white', blue) +
      dot(goal, 12, 'none', blue) +
      dot(tip, 6, 'white', '#192d3e');
    const gap = goalAngle - angle;
    const hint =
      gap === 0
        ? tr('In the ring!', 'Přímo v kroužku!')
        : gap > 0
          ? tr('Bend a little more.', 'Ještě trochu ohni loket.')
          : tr('Past the ring. Try straightening.', 'Už jsi za kroužkem. Zkus loket natáhnout.');
    output.innerHTML = `${tr('Elbow', 'Loket')} ${inlineMath(`${angle}°`)} · ${hint}`;
    svg.setAttribute('aria-label', output.textContent);
  }
  draw();
}
function pushLab(el) {
  const [svg, controls, output] = setup(el, tr('Table viewed from above', 'Stůl při pohledu shora'));
  svg.setAttribute('viewBox', '0 0 440 250');
  controls.classList.add('experiment-controls');
  controls.innerHTML = `
    <label>${tr('Aim', 'Směr')} <select name="edge">
      <option value="0">${tr('Top edge', 'Horní okraj')}</option>
      <option value="1">${tr('Right edge', 'Pravý okraj')}</option>
      <option value="2">${tr('Bottom edge', 'Dolní okraj')}</option>
      <option value="3">${tr('Left edge', 'Levý okraj')}</option>
    </select></label>
    <label>${tr('Rolling distance (cm)', 'Dojezd míčku (cm)')}
      <input type="range" min="10" max="60" step="5" value="30" name="distance">
      <span class="inline-math" data-distance aria-hidden="true"></span>
    </label>
    <button type="button">${tr('Try the push', 'Zkus odstrčit')}</button>`;

  const edge = controls.querySelector('select');
  const distance = controls.querySelector('input');
  const start = [216, 143];
  // The model draws 3 SVG units per centimetre. The ball centre is a point.
  const edges = [
    { angle: -90, gap: 35 },
    { angle: 0, gap: 47 },
    { angle: 90, gap: 22 },
    { angle: 180, gap: 46 },
  ];
  const point = (angle, distance) => polar(start, distance, radians(-angle));

  function draw(tried) {
    const { angle, gap } = edges[Number(edge.value)];
    const travel = distance.valueAsNumber;
    const ball = tried ? point(angle, 3 * Math.min(travel, gap + 7)) : start;
    const arrow = point(angle, 61);
    controls.querySelector('[data-distance]').textContent = travel;
    svg.innerHTML = `
      <rect x="78" y="38" width="279" height="171" rx="4" fill="#ead5b6" stroke="#9e7d59" stroke-width="2"/>
      ${line(point(angle, -38), arrow, blue, 4, 'stroke-dasharray="6 6"')}
      <path d="M -11 -7 L 0 0 L -11 7" fill="none" stroke="${blue}" stroke-width="4" stroke-linecap="round"
        transform="translate(${arrow.join(' ')}) rotate(${angle})"/>
      <g transform="translate(${start.join(' ')}) rotate(${angle})">
        <rect x="-56" y="-10" width="32" height="20" rx="5" fill="${blue}"/>
        <path d="M -25 -8 H -17 M -25 -2 H -15 M -25 4 H -15 M -25 9 H -19"
          fill="none" stroke="${blue}" stroke-width="3" stroke-linecap="round"/>
      </g>
      ${tried ? line(start, ball, orange, 3, 'stroke-dasharray="4 6"') : ''}
      ${dot(ball, 10, '#b83045', 'white')}`;

    const outcome =
      travel > gap
        ? tr('Over the edge!', 'Míček přejel přes okraj!')
        : travel === gap
          ? tr('Right at the edge.', 'Přímo na okraji.')
          : tr('Still on the table.', 'Míček zůstal na stole.');
    output.innerHTML = tried
      ? `${outcome} ${tr('Edge distance', 'Vzdálenost k okraji')} ${inlineMath(`${gap} cm`)}.`
      : tr(
          'The hand starts behind the ball. Choose a direction and try it.',
          'Ruka začíná za míčkem. Zvol směr a vyzkoušej ho.',
        );
    svg.setAttribute('aria-label', `${edge.selectedOptions[0].textContent} · ${travel} cm · ${output.textContent}`);
  }

  controls.addEventListener('input', () => draw(false));
  controls.querySelector('button').addEventListener('click', () => draw(true));
  draw(false);
}

document.querySelectorAll('[data-lab]').forEach((el) => {
  if (el.dataset.lab === 'control') feedbackLab(el);
  else if (el.dataset.lab === 'jog') jogLab(el);
  else if (el.dataset.lab === 'push') pushLab(el);
  else armLab(el, el.dataset.lab === 'ik' || el.dataset.lab === 'ik-triangles');
});
