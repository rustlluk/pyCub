const cs = document.documentElement.lang === 'cs';
const kids = document.body.classList.contains('kids');
const labels = cs
  ? {
      model: 'Pohled shora · Zjednodušený model',
      head: 'Hlava',
      ball: 'Míček',
      gaze: 'Směr pohledu',
      target: 'Směr k míčku',
      aligned: 'iCub se dívá na míček!',
      left: 'Otoč hlavu doleva.',
      right: 'Otoč hlavu doprava.',
      angle: 'Úhel mezi paprsky',
      correction: 'Korekce v modelu',
    }
  : {
      model: 'Top view · Simplified model',
      head: 'Head',
      ball: 'Ball',
      gaze: 'Gaze direction',
      target: 'Direction to the ball',
      aligned: 'iCub is looking at the ball!',
      left: 'Turn the head left.',
      right: 'Turn the head right.',
      angle: 'Opening angle',
      correction: 'Turn in the model',
    };

const radians = (degrees) => (degrees * Math.PI) / 180;
const signed = new Intl.NumberFormat(cs ? 'cs' : 'en', { signDisplay: 'exceptZero' });
const signedAngle = (angle) => signed.format(angle).replace('-', '−') + '°';
const headColor = '#0065bd';
const ballColor = '#b02436';

for (const panel of document.querySelectorAll('[data-lab="aim"], [data-lab="camera"]')) {
  const camera = panel.dataset.lab === 'camera';
  panel.innerHTML = `
    <div class="lab-title">${labels.model}</div>
    <canvas width="${camera ? 780 : 600}" height="340" aria-hidden="true"></canvas>
    <ul class="gaze-legend">
      <li class="gaze-key">${labels.gaze}</li>
      <li class="ball-key">${labels.target}</li>
    </ul>
    <div class="controls">
      <label>${labels.ball}
        <input name="ball" type="range" min="-55" max="55" value="${camera ? 12 : 28}">
        <span class="inline-math" data-value="ball" aria-hidden="true"></span>
      </label>
      <label>${labels.head}
        <input name="head" type="range" min="-55" max="55" value="-8">
        <span class="inline-math" data-value="head" aria-hidden="true"></span>
      </label>
      ${camera ? `<button type="button" class="correct-gaze">${cs ? 'Opravit pohled' : 'Correct gaze'}</button>` : ''}
    </div>
    <output aria-live="polite"></output>`;

  const ball = panel.querySelector('[name="ball"]');
  const head = panel.querySelector('[name="head"]');
  const ballValue = panel.querySelector('[data-value="ball"]');
  const headValue = panel.querySelector('[data-value="head"]');
  const result = panel.querySelector('output');
  const canvas = panel.querySelector('canvas');
  const ctx = canvas.getContext('2d');
  const x = camera ? 245 : canvas.width / 2;
  const y = 282;
  const radius = 218;
  const halfView = 25;

  function drawCamera(a, turn) {
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.arc(x, y, radius + 16, a - radians(halfView), a + radians(halfView));
    ctx.closePath();
    ctx.fillStyle = '#dceef4';
    ctx.fill();

    const [left, top, width, height] = [502, 91, 254, 156];
    ctx.fillStyle = '#e0eef4';
    ctx.fillRect(left, top, width, height);
    ctx.fillStyle = '#e6cfaa';
    ctx.fillRect(left, top + 81, width, height - 81);
    ctx.strokeStyle = '#648195';
    ctx.lineWidth = 2;
    ctx.strokeRect(left, top, width, height);
    ctx.beginPath();
    ctx.moveTo(left + width / 2, top + 10);
    ctx.lineTo(left + width / 2, top + height - 10);
    ctx.setLineDash([6, 6]);
    ctx.stroke();
    ctx.setLineDash([]);

    const visible = Math.abs(turn) <= halfView;
    if (visible) {
      const offset = Math.tan(radians(turn)) / Math.tan(radians(halfView));
      ctx.beginPath();
      ctx.arc(left + width / 2 + offset * (width / 2 - 13), top + 103, 12, 0, Math.PI * 2);
      ctx.fillStyle = ballColor;
      ctx.fill();
    }
    const visibility = visible
      ? cs
        ? 'Míček v záběru'
        : 'Ball in view'
      : cs
        ? 'Míček mimo záběr'
        : 'Ball out of view';
    ctx.fillStyle = '#182c40';
    ctx.font = '600 23px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(cs ? 'Obraz kamery' : 'Camera view', left + width / 2, top - 16);
    ctx.fillText(visibility, left + width / 2, top + height + 32);
    return visibility;
  }

  function draw() {
    const ballAngle = Number(ball.value);
    const headAngle = Number(head.value);
    const turn = ballAngle - headAngle;
    const ballText = signedAngle(ballAngle);
    const headText = signedAngle(headAngle);
    ballValue.textContent = ballText;
    headValue.textContent = headText;
    ball.setAttribute('aria-valuetext', ballText);
    head.setAttribute('aria-valuetext', headText);

    result.innerHTML = kids
      ? turn === 0
        ? labels.aligned
        : turn < 0
          ? labels.left
          : labels.right
      : `${labels.angle} ${inlineMath(`${Math.abs(turn)}°`)} · ${labels.correction} ${inlineMath(signedAngle(turn))}`;

    const a = radians(headAngle - 90);
    const b = radians(ballAngle - 90);
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (camera) result.append(` · ${drawCamera(a, turn)}`);

    // Guide arc for the target slider.
    ctx.beginPath();
    ctx.arc(x, y, radius, radians(-145), radians(-35));
    ctx.strokeStyle = '#b3c9d6';
    ctx.lineWidth = 2;
    ctx.stroke();

    if (turn !== 0) {
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.arc(x, y, 80, Math.min(a, b), Math.max(a, b));
      ctx.closePath();
      ctx.fillStyle = '#fae5ac';
      ctx.fill();
    }

    const bx = x + radius * Math.cos(b);
    const by = y + radius * Math.sin(b);
    const gx = x + radius * Math.cos(a);
    const gy = y + radius * Math.sin(a);

    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(gx, gy);
    ctx.strokeStyle = headColor;
    ctx.lineWidth = 7;
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx, by);
    ctx.strokeStyle = ballColor;
    ctx.lineWidth = 4;
    ctx.setLineDash([11, 10]);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    ctx.arc(bx, by, 13, 0, Math.PI * 2);
    ctx.fillStyle = ballColor;
    ctx.fill();

    if (turn !== 0) {
      ctx.beginPath();
      ctx.moveTo(gx + 5 * Math.cos(a), gy + 5 * Math.sin(a));
      for (const angle of [a + 2.67, a - 2.67]) {
        ctx.lineTo(gx + 22 * Math.cos(angle), gy + 22 * Math.sin(angle));
      }
      ctx.closePath();
      ctx.fillStyle = headColor;
      ctx.fill();
    }

    ctx.beginPath();
    ctx.arc(x, y, 10, 0, Math.PI * 2);
    ctx.fillStyle = '#182c40';
    ctx.fill();
  }

  panel.addEventListener('input', draw);
  const correction = panel.querySelector('.correct-gaze');
  if (correction)
    correction.addEventListener('click', () => {
      const error = ball.valueAsNumber - head.valueAsNumber;
      head.valueAsNumber += Math.sign(error) * Math.ceil(Math.abs(error) / 2);
      draw();
    });
  draw();
}
