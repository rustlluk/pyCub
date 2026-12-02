(() => {
  const cs = document.documentElement.lang === 'cs';
  const kids = document.body.classList.contains('kids');
  const label = (en, cz) => cs ? cz : en;
  const decimal = digits => new Intl.NumberFormat(cs ? 'cs-CZ' : 'en', {
    minimumFractionDigits: digits, maximumFractionDigits: digits,
  });
  const number = decimal(2);
  const velocity = decimal(3);
  const ink = '#182c40';
  const blue = '#0065bd';
  const orange = '#a6520a';
  const teal = '#15796c';

  function line(ctx, points, color, width, dashed = false) {
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [8, 8] : []);
    ctx.moveTo(...points[0]);
    points.slice(1).forEach(point => ctx.lineTo(...point));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function dot(ctx, x, y, radius, color) {
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.fill();
  }

  function arrow(ctx, [x, y], [dx, dy], color, width, dashed = false) {
    const length = Math.hypot(dx, dy);
    if (length < 2) return;
    const tip = [x + dx, y + dy];
    const ux = dx / length;
    const uy = dy / length;
    const head = Math.min(13, length * 0.45);
    line(ctx, [[x, y], tip], color, width, dashed);
    line(ctx, [
      [tip[0] - head * (ux - 0.45 * uy), tip[1] - head * (uy + 0.45 * ux)],
      tip,
      [tip[0] - head * (ux + 0.45 * uy), tip[1] - head * (uy - 0.45 * ux)],
    ], color, width);
  }

  function diagram(panel, title, caption, keys, controls) {
    panel.innerHTML = `
      <div class="lab-title">${title}</div>
      <canvas width="600" height="276" role="img" aria-label="${caption}"></canvas>
      <ul class="legend">${keys.map(([style, name]) =>
        `<li><span class="${style}"></span>${name}</li>`).join('')}</ul>
      <div class="controls">${controls}</div>
      <output aria-live="polite"></output>`;
    return {
      ctx: panel.querySelector('canvas').getContext('2d'),
      output: panel.querySelector('output'),
    };
  }

  function skinLab(panel) {
    const { ctx, output } = diagram(panel,
      label('Taxels on one skin link', 'Taxely na jednom článku'),
      label('Two clusters of skin points with arrows showing the normal and retreat at the selected cluster.',
        'Dva shluky bodů na kůži se šipkami normály a úhybu ve vybraném shluku.'),
      [
        ['normal', label(kids ? 'Toward the ball' : 'Outward normal', kids ? 'K míčku' : 'Vnější normála')],
        ['retreat', label('Retreat', 'Úhyb')],
      ],
      ['A', 'B'].map((name, i) => `<button type="button" aria-pressed="${i === 0}">
        ${label(kids ? 'Group' : 'Cluster', kids ? 'Skupina' : 'Shluk')} ${name}</button>`).join(''));

    const clusters = [
      { name: 'A', points: [[1, 2], [1, 3], [2, 2], [2, 3], [2, 4], [3, 3]], normal: [-29, -70] },
      { name: 'B', points: [[1, 8], [2, 8], [2, 9]], normal: [29, -70] },
    ];
    const buttons = [...panel.querySelectorAll('button')];
    const project = (row, col) => [51 + 42 * col + 14 * row, 80 + 27 * row + 0.85 * (col - 5) ** 2];

    function draw() {
      const active = clusters.filter((_, i) => buttons[i].getAttribute('aria-pressed') === 'true');
      const selected = active.reduce((largest, cluster) =>
        !largest || cluster.points.length > largest.points.length ? cluster : largest, null);
      ctx.clearRect(0, 0, 600, 276);

      ctx.beginPath();
      ctx.moveTo(28, 93);
      ctx.quadraticCurveTo(250, 19, 494, 91);
      ctx.lineTo(551, 220);
      ctx.quadraticCurveTo(355, 245, 86, 220);
      ctx.closePath();
      ctx.fillStyle = '#e0eaef';
      ctx.fill();

      for (let row = 0; row < 5; row += 1) {
        for (let col = 0; col < 11; col += 1) {
          const cluster = active.find(group => group.points.some(([r, c]) => r === row && c === col));
          const [x, y] = project(row, col);
          dot(ctx, x, y, cluster ? 8 : 4.5, cluster ? (cluster === selected ? blue : '#8053a0') : '#9db1be');
        }
      }

      ctx.font = 'bold 22px system-ui, sans-serif';
      ctx.fillStyle = ink;
      ctx.fillText('A', 152, 250);
      ctx.fillText('B', 433, 250);

      if (selected) {
        const points = selected.points.map(([row, col]) => project(row, col));
        const centroid = [0, 1].map(axis =>
          points.reduce((sum, point) => sum + point[axis], 0) / points.length);
        arrow(ctx, centroid, selected.normal, orange, 4);
        arrow(ctx, centroid, selected.normal.map(component => -component), teal, 4);
        dot(ctx, ...centroid, 5, ink);
      }

      const counts = clusters.map(cluster =>
        `${cluster.name} ${active.includes(cluster) ? cluster.points.length : 0}`).join(' · ');
      const selection = selected
        ? `${label('Selected', 'Výběr')} ${selected.name}`
        : label('No active contact', 'Žádný aktivní kontakt');
      output.textContent = `${counts} · ${selection}`;
    }

    buttons.forEach(button => button.addEventListener('click', () => {
      button.setAttribute('aria-pressed', button.getAttribute('aria-pressed') !== 'true');
      draw();
    }));
    draw();
  }

  function drawRobotBody(ctx) {
    ctx.clearRect(0, 0, ctx.canvas.width, ctx.canvas.height);
    line(ctx, [[230, 120], [370, 120]], '#83a4b7', 27);
    line(ctx, [[330, 188], [356, 249]], '#83a4b7', 22);
    ctx.fillStyle = '#d9e7ee';
    ctx.fillRect(244, 91, 112, 93);
    ctx.strokeStyle = '#83a4b7';
    ctx.lineWidth = 3;
    ctx.strokeRect(244, 91, 112, 93);
    dot(ctx, 300, 58, 31, blue);
    dot(ctx, 300, 58, 21, '#d9e7ee');
  }

  const leftArm = { name: label('Left arm', 'Levá ruka'), joint: [221, 130], tip: [155, 190], retreat: 28 };
  const rightArm = { name: label('Right arm', 'Pravá ruka'), joint: [379, 130], tip: [445, 190], retreat: -28 };
  const leftLeg = { name: label('Left leg', 'Levá noha'), joint: [270, 188], tip: [244, 249], retreat: 25 };
  const limbs = [leftArm, rightArm, leftLeg];
  const tipRadius = 10;
  const ballRadius = 16;
  const ballOffset = 22;
  const ballColor = '#b83045';
  const retreatLegend = [['target', label('Starting pose', 'Výchozí poloha')], ['retreat', label('Retreat', 'Úhyb')]];

  function drawLimb(ctx, { joint, tip, retreat }, progress) {
    const [x, y] = tip;
    const endX = x + retreat * progress;
    const color = progress > 0 ? teal : '#83a4b7';
    if (progress > 0) {
      ctx.save();
      ctx.globalAlpha = 0.5;
      line(ctx, [joint, tip], orange, 8, true);
      ctx.beginPath();
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 2.5;
      ctx.arc(x, y, tipRadius, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.restore();
      arrow(ctx, [x, y + 22], [retreat * 1.5 * progress, 0], teal, 3);
    }
    line(ctx, [joint, [endX, y]], color, 18);
    dot(ctx, ...joint, 10, blue);
    dot(ctx, endX, y, tipRadius, color);
  }

  function retreatLab(panel) {
    const { ctx, output } = diagram(panel,
      label('Robot from behind · Simplified model', 'Robot zezadu · Zjednodušený model'),
      label('A robot with a ball near each active limb. The selected limbs move away independently.',
        'U každé aktivní končetiny je míček. Vybrané končetiny uhýbají nezávisle.'),
      retreatLegend,
      limbs.map(limb => `<button type="button" aria-pressed="false">${limb.name}</button>`).join(''));
    const buttons = [...panel.querySelectorAll('button')];

    function draw() {
      drawRobotBody(ctx);
      const active = [];
      limbs.forEach((limb, i) => {
        const contact = buttons[i].getAttribute('aria-pressed') === 'true';
        if (contact) {
          const [x, y] = limb.tip;
          active.push(limb.name);
          dot(ctx, x - Math.sign(limb.retreat) * ballOffset, y, ballRadius, ballColor);
        }
        drawLimb(ctx, limb, contact ? 1 : 0);
      });
      output.textContent = active.length
        ? `${label('Retreating', 'Uhýbá')} · ${active.join(' · ')}`
        : label('No ball close to the skin.', 'U kůže není žádný míček.');
    }

    buttons.forEach(button => button.addEventListener('click', () => {
      button.setAttribute('aria-pressed', button.getAttribute('aria-pressed') !== 'true');
      draw();
    }));
    draw();
  }

  const dropExamples = [
    { name: label('Leg', 'Noha'), targets: [leftLeg] },
    { name: label('Arm', 'Ruka'), targets: [rightArm] },
    { name: label('Leg and arm', 'Noha a ruka'), targets: [leftLeg, rightArm] },
    { name: label('Leg and both arms', 'Noha a obě ruce'), targets: [leftLeg, leftArm, rightArm] },
  ];
  const dropControls = dropExamples.map(({ name }) =>
    `<button type="button" aria-pressed="false">${name}</button>`).join('') +
    `<button type="button" class="drop-balls" disabled>${label('Drop balls', 'Pustit míčky')}</button>`;

  function connectDropControls(panel, output, select, drop) {
    const options = [...panel.querySelectorAll('button[aria-pressed]')];
    const dropButton = panel.querySelector('.drop-balls');
    let active;
    options.forEach((button, index) => button.addEventListener('click', () => {
      active = index;
      options.forEach(option => option.setAttribute('aria-pressed', option === button));
      select(index);
      dropButton.disabled = false;
      output.textContent = label('Ready to drop', 'Míčky jsou připravené.');
    }));
    dropButton.addEventListener('click', () => drop(active));
    output.textContent = label('Choose an example.', 'Vyber si pokus.');
  }

  function ballDropLab(panel) {
    const { ctx, output } = diagram(panel,
      label('Falling balls · Simplified model', 'Padající míčky · Zjednodušený model'),
      label('A robot seen from behind. Balls fall onto the selected limbs, which then move away.',
        'Robot zezadu. Míčky se dotknou vybraných částí těla a ty pak uhnou.'),
      retreatLegend, dropControls);
    const dropTime = 950;
    const retreatStart = dropTime + 220;
    const duration = retreatStart + 720;
    // At first contact the edges of the ball and the hand or foot just meet.
    const contactOffset = Math.sqrt((tipRadius + ballRadius) ** 2 - ballOffset ** 2);
    let frame;

    function draw(targets, elapsed) {
      const afterContact = Math.max(0, elapsed - retreatStart);
      const retreatProgress = Math.min(1, afterContact / 380);
      const atContact = elapsed >= dropTime && elapsed < retreatStart;
      const fallProgress = Math.min(1, elapsed / dropTime) ** 2;
      drawRobotBody(ctx);
      limbs.forEach(limb => {
        const hit = targets.includes(limb);
        if (hit && atContact) dot(ctx, ...limb.tip, 14, orange);
        drawLimb(ctx, limb, hit ? retreatProgress : 0);
      });
      targets.forEach(limb => {
        const [x, y] = limb.tip;
        // Start the leg's ball below the robot's arm so it has a clear path to the foot.
        const distance = limb === leftLeg ? 60 : 115;
        const ballY = y - contactOffset - distance * (1 - fallProgress) +
          0.23 * Math.max(0, afterContact - 140);
        dot(ctx, x - Math.sign(limb.retreat) * ballOffset, ballY, ballRadius, ballColor);
      });
    }

    connectDropControls(panel, output, index => {
      cancelAnimationFrame(frame);
      draw(dropExamples[index].targets, 0);
    }, index => {
      const { targets } = dropExamples[index];
      const result = `${label('Moved away', 'Uhýbá')} · ${targets.map(limb => limb.name).join(' · ')}`;
      cancelAnimationFrame(frame);
      if (matchMedia('(prefers-reduced-motion: reduce)').matches) {
        draw(targets, duration);
        output.textContent = result;
        return;
      }

      const start = performance.now();
      const falling = label('Balls falling…', 'Míčky padají…');
      const contact = label('Contact', 'Dotek');
      function animate(now) {
        const elapsed = Math.min(duration, now - start);
        const status = elapsed < dropTime ? falling : elapsed < retreatStart ? contact : result;
        draw(targets, elapsed);
        if (status !== output.textContent) output.textContent = status;
        if (elapsed < duration) frame = requestAnimationFrame(animate);
      }
      animate(start);
    });
    draw([], 0);
  }

  function simulatorDropLab(panel) {
    const caption = label('Simulator footage', 'Záznam ze simulátoru');
    const playError = label('Could not play the clip.', 'Záznam se nepodařilo přehrát.');
    panel.innerHTML = `
      <div class="lab-title">${caption}</div>
      <video muted playsinline preload="auto" poster="assets/drop-1.jpg" aria-label="${caption}"></video>
      <div class="controls">${dropControls}</div>
      <output aria-live="polite"></output>`;
    const video = panel.querySelector('video');
    const output = panel.querySelector('output');
    connectDropControls(panel, output, index => {
      const path = `assets/drop-${index + 1}`;
      video.pause();
      video.poster = `${path}.jpg`;
      video.setAttribute('aria-label', `${caption} · ${dropExamples[index].name}`);
      video.innerHTML = `<source src="${path}.webm" type="video/webm">
        <source src="${path}.mp4" type="video/mp4">`;
      video.load();
    }, () => {
      video.currentTime = 0;
      video.play().catch(error => {
        if (error.name !== 'AbortError') output.textContent = playError;
      });
    });
    video.addEventListener('playing', () => {
      output.textContent = label('Playing…', 'Přehrává se…');
    });
    video.addEventListener('pause', () => {
      if (video.currentTime > 0 && !video.ended) output.textContent = label('Paused', 'Pozastaveno');
    });
    video.addEventListener('ended', () => {
      output.textContent = label('Ready to replay', 'Míčky můžeš pustit znovu.');
    });
  }

  function armLab(panel) {
    const damped = panel.dataset.lab === 'arm-damped';
    const { ctx, output } = diagram(panel,
      label('Planar arm · Link lengths 0.45 m and 0.38 m', 'Rovinné rameno · Délky článků 0,45 m a 0,38 m'),
      label('A planar arm with arrows at the tip for the requested and achieved velocity.',
        'Rovinné rameno se šipkami požadované a výsledné rychlosti na jeho konci.'),
      [
        ['target', label('Requested +0.10 m/s along x', 'Požadavek +0,10 m/s v ose x')],
        ['retreat', label('Achieved velocity', 'Výsledná rychlost')],
      ],
      `<label class="slider"><span>${label('Elbow angle', 'Úhel lokte')}</span>
        <input type="range" name="angle" min="0" max="120" value="${damped ? 5 : 60}">
        <span data-value="angle" aria-hidden="true"></span>
      </label>
      <label class="method"><span>${label('Method', 'Metoda')}</span><select name="method">
        <option value="pinv">${label('Pseudoinverse', 'Pseudoinverze')}</option>
        <option value="transpose">${label('Transpose', 'Transpozice')}</option>
        <option value="dls"${damped ? ' selected' : ''}>${label('Damped least squares', 'Tlumené nejmenší čtverce')}</option>
      </select></label>
      <label class="slider"><span>λ (m/rad)</span>
        <input type="range" name="lambda" min="0.01" max="0.40" step="0.01" value="0.10">
        <span data-value="lambda" aria-hidden="true"></span>
      </label>`);

    const angle = panel.querySelector('[name=angle]');
    const method = panel.querySelector('[name=method]');
    const lambda = panel.querySelector('[name=lambda]');
    const angleValue = panel.querySelector('[data-value=angle]');
    const lambdaValue = panel.querySelector('[data-value=lambda]');
    const l1 = 0.45;
    const l2 = 0.38;
    const target = 0.10;

    function draw() {
      const theta = Number(angle.value) * Math.PI / 180;
      const x = l2 * Math.cos(theta);
      const y = l2 * Math.sin(theta);
      // At q1 = 0, J = [[a, a], [b, c]] in m/rad.
      const a = -y;
      const b = l1 + x;
      const c = x;
      const damping = Number(lambda.value);
      let q1, q2;

      if (method.value === 'transpose') {
        // α = 1 (rad/m)^2 and the target has zero y component.
        q1 = q2 = a * target;
      } else if (method.value === 'dls') {
        const m11 = 2 * a * a + damping ** 2;
        const m12 = a * (b + c);
        const m22 = b * b + c * c + damping ** 2;
        const det = m11 * m22 - m12 * m12;
        const u = m22 * target / det;
        const v = -m12 * target / det;
        q1 = a * u + b * v;
        q2 = a * u + c * v;
      } else if (a === 0) {
        // At full extension the reachable direction is vertical.
        q1 = q2 = 0;
      } else {
        const det = a * (c - b);
        q1 = c * target / det;
        q2 = -b * target / det;
      }

      const vx = a * (q1 + q2);
      const vy = b * q1 + c * q2;
      const project = (px, py) => [116 + 305 * px, 220 - 305 * py];
      const base = project(0, 0);
      const elbow = project(l1, 0);
      const tip = project(l1 + x, y);
      ctx.clearRect(0, 0, 600, 276);
      arrow(ctx, [40, 233], [40, 0], '#718a9a', 2);
      arrow(ctx, [40, 233], [0, -40], '#718a9a', 2);
      ctx.font = '18px system-ui, sans-serif';
      ctx.fillStyle = ink;
      ctx.fillText('x', 88, 239);
      ctx.fillText('y', 34, 182);
      line(ctx, [base, elbow, tip], '#c3d6e5', 20);
      line(ctx, [base, elbow, tip], blue, 4);
      dot(ctx, ...base, 11, ink);
      dot(ctx, ...elbow, 9, ink);
      arrow(ctx, tip, [1000 * target, 0], orange, 5, true);
      arrow(ctx, tip, [1000 * vx, -1000 * vy], teal, 2);
      dot(ctx, ...tip, 6, ink);

      const angleText = `${angle.value}°`;
      const dampingText = number.format(damping);
      angleValue.textContent = angleText;
      lambdaValue.textContent = dampingText;
      angle.setAttribute('aria-valuetext', angleText);
      lambda.setAttribute('aria-valuetext', `${dampingText} m/rad`);
      lambda.disabled = method.value !== 'dls';
      output.textContent = `${label('Joint-rate norm', 'Norma rychlostí kloubů')} ${number.format(Math.hypot(q1, q2))} rad/s · ` +
        `${label('Velocity error', 'Chyba rychlosti')} ${velocity.format(Math.hypot(vx - target, vy))} m/s`;
    }

    angle.addEventListener('input', draw);
    lambda.addEventListener('input', draw);
    method.addEventListener('change', draw);
    draw();
  }

  document.querySelectorAll('[data-lab]').forEach(panel => {
    if (panel.dataset.lab === 'skin') skinLab(panel);
    else if (panel.dataset.lab === 'retreat') retreatLab(panel);
    else if (panel.dataset.lab === 'ball-drop') ballDropLab(panel);
    else if (panel.dataset.lab === 'simulator-drop') simulatorDropLab(panel);
    else armLab(panel);
  });

  document.querySelectorAll('[data-skin-compare]').forEach(figure => {
    const [before, contact] = figure.querySelectorAll('img');
    const caption = figure.querySelector('[aria-live]');
    const button = figure.querySelector('button');
    const beforeCaption = caption.textContent;
    const showContact = button.textContent;
    button.addEventListener('click', () => {
      const atContact = contact.hidden;
      before.hidden = atContact;
      contact.hidden = !atContact;
      caption.textContent = atContact ? label('At contact', 'Při dotyku') : beforeCaption;
      button.textContent = atContact ? label('Show before drop', 'Ukázat stav před pádem') : showContact;
    });
  });
})();
