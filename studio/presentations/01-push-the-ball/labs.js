// All diagram coordinates are computed from the same 10 cm + 10 cm model.
const kids = document.body.classList.contains('kids');
const cs = document.documentElement.lang === 'cs';
const tr = (en, cz) => cs ? cz : en;
const number = new Intl.NumberFormat(cs ? 'cs' : 'en', {minimumFractionDigits: 1, maximumFractionDigits: 1});
const coords = (x, y) => cs ? `(${x}; ${y})` : `(${x}, ${y})`;
const blue = '#0065bd';
const orange = '#c75a16';
const radians = degrees => degrees * Math.PI / 180;
const degrees = angle => angle * 180 / Math.PI;
const polar = (origin, length, angle) => [
  origin[0] + length * Math.cos(angle), origin[1] - length * Math.sin(angle),
];
function line(a, b, color, width, extra = '') {
  return `<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}" stroke="${color}" stroke-width="${width}" stroke-linecap="round" ${extra}/>`;
}
function dot(point, radius, fill, stroke) {
  return `<circle cx="${point[0]}" cy="${point[1]}" r="${radius}" fill="${fill}" stroke="${stroke}" stroke-width="3"/>`;
}
function setup(el, label) {
  el.innerHTML = `<div class="lab-title">${label}</div><svg role="img" viewBox="0 0 440 330"></svg><div class="controls"></div><output aria-live="polite"></output>`;
  return [el.querySelector('svg'), el.querySelector('.controls'), el.querySelector('output')];
}
function armLab(el, inverse) {
  const [svg, controls, output] = setup(el, inverse ? tr('Choose a target', 'Vyber cíl') : tr('Two-link arm', 'Dvoučlánková paže'));
  // Angles increase counterclockwise. +x is right and +y is up.
  const base = [161, 184], scale = 8;
  let shoulder = 0, elbow = 90, branch = 1, selected = 0;
  const targets = [[10, 10], [15, 4], [25, 0]];
  const sliders = [];
  const choices = [];
  let flip;
  if (inverse) {
    [tr('Near', 'Blízko'), tr('Across', 'Stranou'), tr('Far away', 'Daleko')].forEach((label, index) => {
      const button = document.createElement('button');
      button.textContent = label;
      button.onclick = () => { selected = index; draw(); };
      controls.append(button);
      choices.push(button);
    });
    flip = document.createElement('button');
    flip.textContent = tr('Flip elbow', 'Otočit loket');
    flip.onclick = () => { branch *= -1; draw(); };
    controls.append(flip);
  } else {
    for (const [label, min, max, val] of [[tr('Shoulder', 'Rameno'), 0, 90, 0], [tr('Elbow', 'Loket'), -90, 90, 90]]) {
      const wrapper = document.createElement('label');
      wrapper.innerHTML = `<span>${label}</span><input aria-label="${label} (${tr("angle in degrees", "úhel ve stupních")})" type="range" min="${min}" max="${max}" value="${val}"><span></span>`;
      const input = wrapper.querySelector('input');
      input.oninput = draw;
      controls.append(wrapper);
      sliders.push(input);
    }
  }
  function draw() {
    const [x, y] = targets[selected];
    const cosElbow = (x*x + y*y - 200) / 200;
    const reachable = !inverse || Math.abs(cosElbow) <= 1;
    if (inverse) {
      // For an unreachable target, illustrate a fully extended arm toward it.
      const bend = reachable ? branch * Math.acos(cosElbow) : 0;
      elbow = degrees(bend);
      shoulder = degrees(Math.atan2(y, x) - Math.atan2(Math.sin(bend), 1 + Math.cos(bend)));
      choices.forEach((button, i) => button.setAttribute('aria-pressed', String(i === selected)));
      flip.disabled = !reachable;
    } else {
      [shoulder, elbow] = sliders.map(input => Number(input.value));
      sliders.forEach(input => { input.nextElementSibling.textContent = input.value + '°'; });
    }
    const joint = polar(base, 10 * scale, radians(shoulder));
    const tip = polar(joint, 10 * scale, radians(shoulder + elbow));
    const target = [base[0] + x * scale, base[1] - y * scale];
    svg.innerHTML = `<path d="M 20 184 H 411 m -5 -3 l 5 3 -5 3 M 161 304 V 13 m -3 5 l 3 -5 3 5" fill="none" stroke="#a1b5bf"/>
      <text x="410" y="202">x</text><text x="174" y="23">y</text>`;
    if (inverse) svg.innerHTML += dot(target, 13, '#fdc9bb', '#aa3618');
    svg.innerHTML += line(base, joint, blue, 14) + line(joint, tip, orange, 11)
      + dot(base, 10, '#e7f5ff', blue) + dot(joint, 8, 'white', blue) + dot(tip, 6, 'white', '#192d3e');
    const cmX = number.format((tip[0] - base[0]) / scale);
    const cmY = number.format((base[1] - tip[1]) / scale);
    const pose = `${tr("Shoulder", "Rameno")} ${Math.round(shoulder)}° · ${tr("Elbow", "Loket")} ${Math.round(elbow)}°`;
    let message = `${tr("Hand", "Ruka")} ${coords(cmX, cmY)} cm`;
    if (inverse) {
      message = reachable ? (kids ? tr('The hand touches the ball!', 'Ruka se dotýká míčku!') : `${tr("Target", "Cíl")} ${coords(x, y)} cm · ${pose}`)
        : (kids ? tr('Fully stretched! The ball is still too far.', 'Ruka je úplně natažená! Míček je pořád moc daleko.') : tr('Target (25, 0) cm · Fully extended, 5 cm short', 'Cíl (25; 0) cm · Při plném natažení chybí 5 cm'));
    }
    output.textContent = message;
    svg.setAttribute('aria-label', `${pose}. ${tr("Hand", "Ruka")} ${coords(cmX, cmY)} cm. ${message}`);
  }
  draw();
}
function feedbackLab(el) {
  const [svg, controls, output] = setup(el, kids ? tr('Aim for the flag', 'Zamiř na vlajku') : tr('Joint feedback simulator', 'Zpětnovazební řízení kloubu'));
  const targetAngle = 60, base = [125, 245];
  let angle = 0;
  for (const [label, change] of [
    [tr('Take a step', 'Udělat krok'), () => { angle += 0.5 * (targetAngle - angle); }],
    [tr('Give it a nudge', 'Šťouchnout'), () => { angle = Math.max(-20, angle - 20); }],
    [tr('Reset', 'Začít znovu'), () => { angle = 0; }],
  ]) {
    const button = document.createElement('button');
    button.textContent = label;
    button.onclick = () => { change(); draw(); };
    controls.append(button);
  }
  function draw() {
    const goal = polar(base, 172, radians(targetAngle));
    const tip = polar(base, 172, radians(angle));
    svg.innerHTML = line(base, goal, '#647b90', 2, 'stroke-dasharray="5 6"')
      + `<path d="M${goal[0]} ${goal[1]} v-34 l28 8 -28 10" stroke="#98431d" fill="#ffc46d"/>`
      + line(base, tip, blue, 14) + dot(base, 11, 'white', blue) + dot(tip, 7, 'white', blue);
    output.textContent = kids ? (targetAngle - angle < 1 ? tr('Within one degree of the flag!', 'Do směru k vlajce chybí méně než jeden stupeň!') : tr(`Still ${number.format(targetAngle-angle)}° to turn.`, `Zbývá otočit o ${number.format(targetAngle-angle)}°.`))
      : `${tr("Reference", "Cíl")} 60° · ${tr("Measured", "Naměřeno")} ${number.format(angle)}° · ${tr("Error", "Odchylka")} ${number.format(targetAngle-angle)}°`;
    svg.setAttribute('aria-label', tr('Joint aiming for a flag. ', 'Paže míří k vlajce. ') + output.textContent);
  }
  draw();
}
function jogLab(el) {
  const [svg, controls, output] = setup(el, tr('Elbow practice', 'Trénink s loktem'));
  const base = [70, 242], elbow = [210, 242];
  const goalAngle = 65;
  const goal = polar(elbow, 155, radians(goalAngle));
  let angle = 45;
  let step = 15;

  const stepLabel = document.createElement('label');
  stepLabel.textContent = tr('Step', 'Krok');
  const select = document.createElement('select');
  for (const size of [5, 15, 30]) select.add(new Option(size + '°', size));
  select.value = step;
  select.onchange = () => { step = Number(select.value); };
  stepLabel.append(select);
  controls.append(stepLabel);
  for (const [label, direction] of [[tr('Bend', 'Ohnout'), 1], [tr('Straighten', 'Natáhnout'), -1]]) {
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
    svg.innerHTML = line(base, elbow, blue, 14) + line(elbow, tip, orange, 11)
      + dot(base, 10, 'white', blue) + dot(elbow, 8, 'white', blue)
      + dot(goal, 12, 'none', blue) + dot(tip, 6, 'white', '#192d3e');
    const gap = goalAngle - angle;
    const hint = gap === 0 ? tr('In the ring!', 'Přímo v kroužku!')
      : gap > 0 ? tr('Bend a little more.', 'Ještě trochu ohni loket.')
        : tr('Past the ring. Try straightening.', 'Už jsi za kroužkem. Zkus loket natáhnout.');
    output.textContent = `${tr('Elbow', 'Loket')} ${angle}° · ${hint}`;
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
      <span data-distance aria-hidden="true"></span>
    </label>
    <button type="button">${tr('Try the push', 'Zkus odstrčit')}</button>`;

  const edge = controls.querySelector('select');
  const distance = controls.querySelector('input');
  const start = [216, 143];
  // The model draws 3 SVG units per centimetre. The ball centre is a point.
  const edges = [
    { angle: -90, gap: 35 }, { angle: 0, gap: 47 },
    { angle: 90, gap: 22 }, { angle: 180, gap: 46 },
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

    const outcome = travel > gap ? tr('Over the edge!', 'Míček přejel přes okraj!')
      : travel === gap ? tr('Right at the edge.', 'Přímo na okraji.')
        : tr('Still on the table.', 'Míček zůstal na stole.');
    output.textContent = tried
      ? `${outcome} ${tr('Edge distance', 'Vzdálenost k okraji')} ${gap} cm.`
      : tr('The hand starts behind the ball. Choose a direction and try it.', 'Ruka začíná za míčkem. Zvol směr a vyzkoušej ho.');
    svg.setAttribute('aria-label', `${edge.selectedOptions[0].textContent} · ${travel} cm · ${output.textContent}`);
  }

  controls.addEventListener('input', () => draw(false));
  controls.querySelector('button').addEventListener('click', () => draw(true));
  draw(false);
}

document.querySelectorAll('[data-lab]').forEach(el => {
  if (el.dataset.lab === 'control') feedbackLab(el);
  else if (el.dataset.lab === "jog") jogLab(el);
  else if (el.dataset.lab === 'push') pushLab(el);
  else armLab(el, el.dataset.lab === 'ik');
});
