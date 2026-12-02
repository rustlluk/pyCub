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

  function retreatLab(panel) {
    const limbs = [
      { name: label('Left arm', 'Levá ruka'), joint: [221, 130], tip: [155, 190], ball: [104, 190], retreat: 28 },
      { name: label('Right arm', 'Pravá ruka'), joint: [379, 130], tip: [445, 190], ball: [496, 190], retreat: -28 },
      { name: label('Left leg', 'Levá noha'), joint: [270, 188], tip: [244, 249], ball: [194, 249], retreat: 25 },
    ];
    const { ctx, output } = diagram(panel,
      label('Robot from behind · Simplified model', 'Robot zezadu · Zjednodušený model'),
      label('A robot with a ball near each active limb. The selected limbs move away independently.',
        'U každé aktivní končetiny je míček. Vybrané končetiny uhýbají nezávisle.'),
      [['target', label('Starting pose', 'Výchozí poloha')], ['retreat', label('Retreat', 'Úhyb')]],
      limbs.map(limb => `<button type="button" aria-pressed="false">${limb.name}</button>`).join(''));
    const buttons = [...panel.querySelectorAll('button')];

    function draw() {
      ctx.clearRect(0, 0, 600, 276);
      line(ctx, [[230, 120], [370, 120]], '#83a4b7', 27);
      line(ctx, [[330, 188], [356, 249]], '#83a4b7', 22);
      ctx.fillStyle = '#d9e7ee';
      ctx.fillRect(244, 91, 112, 93);
      ctx.strokeStyle = '#83a4b7';
      ctx.lineWidth = 3;
      ctx.strokeRect(244, 91, 112, 93);
      dot(ctx, 300, 58, 31, blue);
      dot(ctx, 300, 58, 21, '#d9e7ee');

      const active = [];
      limbs.forEach(({ name, joint, tip, ball, retreat }, i) => {
        const contact = buttons[i].getAttribute('aria-pressed') === 'true';
        const [x, y] = tip;
        if (contact) {
          active.push(name);
          line(ctx, [joint, tip], orange, 3, true);
          dot(ctx, ...ball, 16, '#b83045');
          arrow(ctx, [x, y + 22], [retreat * 1.5, 0], teal, 3);
        }
        const endX = x + (contact ? retreat : 0);
        line(ctx, [joint, [endX, y]], contact ? teal : '#83a4b7', 18);
        dot(ctx, ...joint, 10, blue);
        dot(ctx, endX, y, 10, contact ? teal : blue);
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
    else armLab(panel);
  });
})();
