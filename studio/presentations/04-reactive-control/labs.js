(() => {
  const cs = document.documentElement.lang === 'cs';
  const kids = document.body.classList.contains('kids');
  const label = (en, cz) => (cs ? cz : en);
  const decimal = (digits) =>
    new Intl.NumberFormat(cs ? 'cs-CZ' : 'en', {
      minimumFractionDigits: digits,
      maximumFractionDigits: digits,
    });
  const number = decimal(2);
  const velocity = decimal(3);
  const signedDecimal = (value) => velocity.format(Math.abs(value) < 0.0005 ? 0 : value).replace('-', '−');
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
    points.slice(1).forEach((point) => ctx.lineTo(...point));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function dot(ctx, x, y, radius, color) {
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.fill();
  }

  function drawAxisLabel(ctx, axis, x, y) {
    ctx.save();
    ctx.font = 'italic 18px "Cambria Math", "DejaVu Serif", serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    // The plots use a light canvas in both deck themes.
    ctx.fillStyle = '#eaf1f5';
    ctx.beginPath();
    ctx.roundRect(x - 9, y - 10, 18, 20, 4);
    ctx.fill();
    ctx.fillStyle = '#103f68';
    ctx.fillText(axis, x, y);
    ctx.restore();
  }

  function arrow(ctx, [x, y], [dx, dy], color, width, dashed = false) {
    const length = Math.hypot(dx, dy);
    if (length < 2) return;
    const tip = [x + dx, y + dy];
    const ux = dx / length;
    const uy = dy / length;
    const head = Math.min(13, length * 0.45);
    line(ctx, [[x, y], tip], color, width, dashed);
    line(
      ctx,
      [
        [tip[0] - head * (ux - 0.45 * uy), tip[1] - head * (uy + 0.45 * ux)],
        tip,
        [tip[0] - head * (ux + 0.45 * uy), tip[1] - head * (uy - 0.45 * ux)],
      ],
      color,
      width,
    );
  }

  function diagram(panel, title, caption, keys, controls) {
    panel.innerHTML = `
      <div class="lab-title">${title}</div>
      <canvas width="600" height="276" role="img" aria-label="${caption}"></canvas>
      ${
        keys.length
          ? `<ul class="legend">${keys
              .map(([style, name]) => `<li><span class="swatch ${style}"></span>${name}</li>`)
              .join('')}</ul>`
          : ''
      }
      <div class="controls">${controls}</div>
      <output aria-live="polite"></output>`;
    return {
      ctx: panel.querySelector('canvas').getContext('2d'),
      output: panel.querySelector('output'),
    };
  }

  function skinLab(panel) {
    const { ctx, output } = diagram(
      panel,
      label('Taxels on one skin link', 'Taxely na jednom článku'),
      label(
        'Two clusters of skin points with arrows showing the normal and retreat at the selected cluster.',
        'Dva shluky bodů na kůži se šipkami normály a úhybu ve vybraném shluku.',
      ),
      [
        ['normal', label(kids ? 'Toward the ball' : 'Outward normal', kids ? 'K míčku' : 'Vnější normála')],
        ['retreat', label('Retreat', 'Úhyb')],
      ],
      ['A', 'B']
        .map(
          (name, i) => `<button type="button" aria-pressed="${i === 0}">
        ${label(kids ? 'Group' : 'Cluster', kids ? 'Skupina' : 'Shluk')} ${name}</button>`,
        )
        .join(''),
    );

    const clusters = [
      {
        name: 'A',
        points: [
          [1, 2],
          [1, 3],
          [2, 2],
          [2, 3],
          [2, 4],
          [3, 3],
        ],
        normal: [-29, -70],
      },
      {
        name: 'B',
        points: [
          [1, 8],
          [2, 8],
          [2, 9],
        ],
        normal: [29, -70],
      },
    ];
    const buttons = [...panel.querySelectorAll('button')];
    const project = (row, col) => [51 + 42 * col + 14 * row, 80 + 27 * row + 0.85 * (col - 5) ** 2];

    function draw() {
      const active = clusters.filter((_, i) => buttons[i].getAttribute('aria-pressed') === 'true');
      const selected = active.reduce(
        (largest, cluster) => (!largest || cluster.points.length > largest.points.length ? cluster : largest),
        null,
      );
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
          const cluster = active.find((group) => group.points.some(([r, c]) => r === row && c === col));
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
        const centroid = [0, 1].map((axis) => points.reduce((sum, point) => sum + point[axis], 0) / points.length);
        arrow(ctx, centroid, selected.normal, orange, 4);
        arrow(
          ctx,
          centroid,
          selected.normal.map((component) => -component),
          teal,
          4,
        );
        dot(ctx, ...centroid, 5, ink);
      }

      const counts = clusters
        .map((cluster) => `${cluster.name} ${active.includes(cluster) ? cluster.points.length : 0}`)
        .join(' · ');
      const selection = selected
        ? `${label('Selected', 'Výběr')} ${selected.name}`
        : label('No active contact', 'Žádný aktivní kontakt');
      output.textContent = `${counts} · ${selection}`;
    }

    buttons.forEach((button) =>
      button.addEventListener('click', () => {
        button.setAttribute('aria-pressed', button.getAttribute('aria-pressed') !== 'true');
        draw();
      }),
    );
    draw();
  }

  function drawRobotBody(ctx) {
    ctx.clearRect(0, 0, ctx.canvas.width, ctx.canvas.height);
    line(
      ctx,
      [
        [230, 120],
        [370, 120],
      ],
      '#83a4b7',
      27,
    );
    line(
      ctx,
      [
        [330, 188],
        [356, 249],
      ],
      '#83a4b7',
      22,
    );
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
  const retreatLegend = [
    ['target', label('Starting pose', 'Výchozí poloha')],
    ['retreat', label('Retreat', 'Úhyb')],
  ];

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
    const { ctx, output } = diagram(
      panel,
      label('Robot from behind · Simplified model', 'Robot zezadu · Zjednodušený model'),
      label(
        'A robot with a ball near each active limb. The selected limbs move away independently.',
        'U každé aktivní končetiny je míček. Vybrané končetiny uhýbají nezávisle.',
      ),
      retreatLegend,
      limbs.map((limb) => `<button type="button" aria-pressed="false">${limb.name}</button>`).join(''),
    );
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

    buttons.forEach((button) =>
      button.addEventListener('click', () => {
        button.setAttribute('aria-pressed', button.getAttribute('aria-pressed') !== 'true');
        draw();
      }),
    );
    draw();
  }

  const dropExamples = [
    { name: label('Leg', 'Noha'), targets: [leftLeg] },
    { name: label('Arm', kids ? 'Ruka' : 'Paže'), targets: [rightArm] },
    { name: label('Leg and arm', kids ? 'Noha a ruka' : 'Noha a paže'), targets: [leftLeg, rightArm] },
    {
      name: label('Leg and both arms', kids ? 'Noha a obě ruce' : 'Noha a obě paže'),
      targets: [leftLeg, leftArm, rightArm],
    },
  ];
  const dropLabel = kids ? label('Drop balls', 'Pustit míčky') : label('Play recording', 'Přehrát záznam');
  const dropControls =
    dropExamples.map(({ name }) => `<button type="button" aria-pressed="false">${name}</button>`).join('') +
    `<button type="button" class="drop-balls" disabled>${dropLabel}</button>`;

  function connectDropControls(panel, output, select, drop) {
    const options = [...panel.querySelectorAll('button[aria-pressed]')];
    const dropButton = panel.querySelector('.drop-balls');
    let active;
    options.forEach((button, index) =>
      button.addEventListener('click', () => {
        active = index;
        options.forEach((option) => option.setAttribute('aria-pressed', option === button));
        select(index);
        dropButton.disabled = false;
        output.textContent = kids
          ? label('Ready to drop', 'Míčky jsou připravené.')
          : label('Ready to play', 'Připraveno k přehrání.');
      }),
    );
    dropButton.addEventListener('click', () => drop(active));
    output.textContent = kids
      ? label('Choose an example.', 'Vyber si pokus.')
      : label('Select a scenario.', 'Vyberte scénář.');
  }

  function ballDropLab(panel) {
    const { ctx, output } = diagram(
      panel,
      label('Falling balls · Simplified model', 'Padající míčky · Zjednodušený model'),
      label(
        'A robot seen from behind. Balls fall onto the selected limbs, which then move away.',
        'Robot zezadu. Míčky se dotknou vybraných částí těla a ty pak uhnou.',
      ),
      retreatLegend,
      dropControls,
    );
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
      limbs.forEach((limb) => {
        const hit = targets.includes(limb);
        if (hit && atContact) dot(ctx, ...limb.tip, 14, orange);
        drawLimb(ctx, limb, hit ? retreatProgress : 0);
      });
      targets.forEach((limb) => {
        const [x, y] = limb.tip;
        // Start the leg's ball below the robot's arm so it has a clear path to the foot.
        const distance = limb === leftLeg ? 60 : 115;
        const ballY = y - contactOffset - distance * (1 - fallProgress) + 0.23 * Math.max(0, afterContact - 140);
        dot(ctx, x - Math.sign(limb.retreat) * ballOffset, ballY, ballRadius, ballColor);
      });
    }

    connectDropControls(
      panel,
      output,
      (index) => {
        cancelAnimationFrame(frame);
        draw(dropExamples[index].targets, 0);
      },
      (index) => {
        const { targets } = dropExamples[index];
        const result = `${label('Moved away', 'Uhýbá')} · ${targets.map((limb) => limb.name).join(' · ')}`;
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
      },
    );
    draw([], 0);
  }

  function simulatorDropLab(panel) {
    const caption = label(
      `Simulator footage · ${inlineMath('0.625×')} speed`,
      `Záznam ze simulátoru · rychlost ${inlineMath('0,625×')}`,
    );
    const playError = label('Could not play the clip.', 'Záznam se nepodařilo přehrát.');
    panel.innerHTML = `
      <div class="lab-title">${caption}</div>
      <video muted playsinline preload="auto" poster="assets/drop-1.jpg"></video>
      <div class="controls">${dropControls}</div>
      <output aria-live="polite"></output>`;
    const video = panel.querySelector('video');
    const videoLabel = panel.querySelector('.lab-title').textContent;
    video.setAttribute('aria-label', videoLabel);
    const output = panel.querySelector('output');
    connectDropControls(
      panel,
      output,
      (index) => {
        const path = `assets/drop-${index + 1}`;
        video.pause();
        video.poster = `${path}.jpg`;
        video.setAttribute('aria-label', `${videoLabel} · ${dropExamples[index].name}`);
        video.innerHTML = `<source src="${path}.webm" type="video/webm">
        <source src="${path}.mp4" type="video/mp4">`;
        video.load();
      },
      () => {
        video.currentTime = 0;
        video.play().catch((error) => {
          if (error.name !== 'AbortError') output.textContent = playError;
        });
      },
    );
    video.addEventListener('playing', () => {
      output.textContent = label('Playing…', 'Přehrává se…');
    });
    video.addEventListener('pause', () => {
      if (video.currentTime > 0 && !video.ended) output.textContent = label('Paused', 'Pozastaveno');
    });
    video.addEventListener('ended', () => {
      output.textContent = kids
        ? label('Ready to replay', 'Míčky můžeš pustit znovu.')
        : label('Ready to replay', 'Připraveno k opětovnému přehrání.');
    });
  }

  function planarArm(lengths, angles) {
    const points = [[0, 0]];
    let heading = 0;
    for (const [i, length] of lengths.entries()) {
      heading += (angles[i] * Math.PI) / 180;
      const [x, y] = points[i];
      points.push([x + length * Math.cos(heading), y + length * Math.sin(heading)]);
    }

    const [tipX, tipY] = points.at(-1);
    const joints = points.slice(0, -1);
    // Each column is the perpendicular to the joint-to-tip vector.
    const jacobian = [joints.map(([, y]) => y - tipY), joints.map(([x]) => tipX - x)];
    return { points, jacobian };
  }

  function drawArmLinks(ctx, points) {
    line(ctx, points, '#c3d6e5', 20);
    line(ctx, points, blue, 4);
    for (const [i, joint] of points.slice(0, -1).entries()) {
      dot(ctx, ...joint, i === 0 ? 11 : points.length > 3 ? 5 : 9, ink);
    }
  }

  function manipulabilityLab(panel) {
    const controls = [
      ['shoulder', label('Shoulder angle', 'Úhel ramene'), -30, 30, 0],
      ['elbow', label('Elbow angle', 'Úhel lokte'), 0, 135, 80],
    ]
      .map(
        ([name, title, min, max, initial]) => `<label class="slider"><span>${title}</span>
      <input type="range" name="${name}" min="${min}" max="${max}" value="${initial}">
      <span class="inline-math" aria-hidden="true"></span></label>`,
      )
      .join('');
    const { ctx, output } = diagram(
      panel,
      label('Tip velocity ellipse', 'Elipsa rychlostí konce paže'),
      label(
        'A planar arm with a velocity ellipse centred on its tip.',
        'Rovinná paže s elipsou rychlostí na jejím konci.',
      ),
      [],
      controls,
    );
    ctx.canvas.height = 360;
    const sliders = [...panel.querySelectorAll('input')];
    function draw() {
      const angles = sliders.map((slider) => {
        const value = slider.valueAsNumber;
        slider.nextElementSibling.textContent = value + '°';
        slider.setAttribute('aria-valuetext', value + '°');
        return value;
      });
      const {
        points,
        jacobian: [[a, b], [c, d]],
      } = planarArm([0.45, 0.38], angles);
      const projected = points.map(([x, y]) => [182 + 210 * x, 184 - 210 * y]);
      const [x, y] = projected.at(-1);
      // Eigenvectors of JJᵀ orient the ellipse. Its semiaxes are the singular values of J.
      const xx = a * a + b * b,
        yy = c * c + d * d,
        xy = a * c + b * d;
      const direction = Math.atan2(2 * xy, xx - yy) / 2;
      const major = Math.sqrt((xx + yy + Math.hypot(xx - yy, 2 * xy)) / 2);
      const minor = Math.abs(a * d - b * c) / major;
      const velocityScale = 96; // pixels per m/s, fixed across poses
      ctx.clearRect(0, 0, ctx.canvas.width, ctx.canvas.height);
      drawArmLinks(ctx, projected);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-direction);
      ctx.strokeStyle = teal;
      ctx.lineWidth = 3;
      ctx.beginPath();
      if (minor < 1e-12) {
        ctx.moveTo(-major * velocityScale, 0);
        ctx.lineTo(major * velocityScale, 0);
      } else {
        ctx.ellipse(0, 0, major * velocityScale, minor * velocityScale, 0, 0, 2 * Math.PI);
        ctx.fillStyle = 'rgba(21, 121, 108, 0.18)';
        ctx.fill();
      }
      ctx.stroke();
      ctx.restore();
      dot(ctx, x, y, 5, ink);
      output.innerHTML = `${label('Major semiaxis', 'Hlavní poloosa')} <span class="inline-math">${velocity.format(
        major,
      )} m/s</span> ·
        ${label('Minor semiaxis', 'Vedlejší poloosa')} <span class="inline-math">${velocity.format(minor)} m/s</span>`;
    }
    panel.addEventListener('input', draw);
    draw();
  }

  function renderMatrix(readout, title, symbol, rows, units = '') {
    const unitLabel = units ? ` ${inlineMath(`(${units})`)}` : '';
    readout.innerHTML = `
      <div class="matrix-label">${title} ${inlineMath(`<var>${symbol}</var>`)}${unitLabel}</div>
      <math><mo>[</mo><mtable columnalign="right">${rows
        .map((row) => `<mtr>${row.map((value) => `<mtd><mn>${signedDecimal(value)}</mn></mtd>`).join('')}</mtr>`)
        .join('')}</mtable><mo>]</mo></math>`;
  }

  function jacobianLab(panel) {
    const { ctx, output } = diagram(
      panel,
      label('Planar arm', 'Rovinná paže'),
      label('Planar arm with adjustable joint angles.', 'Rovinná paže s nastavitelnými úhly kloubů.'),
      [],
      `<label class="slider"><span>${label('Joint count', 'Počet kloubů')}</span>
        <input type="range" name="joints" min="2" max="7" value="2">
        <span class="inline-math" data-joint-count aria-hidden="true"></span>
      </label>
      <div class="joint-sliders"></div>`,
    );
    output.remove();
    panel.querySelector('.controls').insertAdjacentHTML(
      'beforebegin',
      `
      <div class="arm-matrices">
        <div class="jacobian-scroll" tabindex="0" role="region" aria-label="${label(
          'Jacobian matrix',
          'Matice jakobiánu',
        )}">
          <div data-matrix="jacobian"></div>
        </div>
      </div>`,
    );
    const count = panel.querySelector('[name=joints]');
    const countValue = panel.querySelector('[data-joint-count]');
    const controls = panel.querySelector('.joint-sliders');
    const readout = panel.querySelector('[data-matrix=jacobian]');
    const angles = [0, 60, 0, 0, 0, 0, 0];

    function draw() {
      const jointCount = count.valueAsNumber;
      // Additional joints subdivide the forearm while keeping the same reach.
      const lengths = [0.45, ...Array(jointCount - 1).fill(0.38 / (jointCount - 1))];
      const { points, jacobian } = planarArm(lengths, angles);
      const projected = points.map(([x, y]) => [195 + 225 * x, 138 - 225 * y]);
      ctx.clearRect(0, 0, 600, 276);
      drawArmLinks(ctx, projected);
      dot(ctx, ...projected.at(-1), 6, ink);
      renderMatrix(readout, label('Jacobian', 'Jakobián'), 'J', jacobian, 'm/rad');
    }

    function updateControls() {
      const jointCount = count.valueAsNumber;
      countValue.textContent = jointCount;
      controls.innerHTML = angles
        .slice(0, jointCount)
        .map((angle, i) => {
          const joint = label(`Joint ${i + 1}`, `Kloub ${i + 1}`);
          return `<label class="slider"><span>${joint}</span>
          <input type="range" data-joint="${i}" min="${i === 0 ? -20 : -120}" max="${
            i === 0 ? 20 : 120
          }" value="${angle}">
          <span class="inline-math" aria-hidden="true"></span>
        </label>`;
        })
        .join('');
      for (const slider of controls.querySelectorAll('input')) updateAngleLabel(slider);
      draw();
    }

    function updateAngleLabel(slider) {
      const angleText = slider.value.replace('-', '−') + '°';
      slider.nextElementSibling.textContent = angleText;
      slider.setAttribute('aria-valuetext', angleText);
    }

    count.addEventListener('input', updateControls);
    controls.addEventListener('input', (event) => {
      const slider = event.target;
      angles[Number(slider.dataset.joint)] = slider.valueAsNumber;
      updateAngleLabel(slider);
      draw();
    });
    updateControls();
  }

  function armMethod([[jx1, jx2], [jy1, jy2]], method, damping) {
    const transpose = [
      [jx1, jy1],
      [jx2, jy2],
    ];
    const determinant = jx1 * jy2 - jx2 * jy1;
    const inverse = method === 'inverse';
    let matrix = null;
    let symbol;

    if (method === 'transpose') {
      matrix = transpose;
      symbol = 'J<sup>T</sup>';
    } else if (method === 'dls' && damping > 0) {
      const m11 = jx1 * jx1 + jx2 * jx2 + damping ** 2;
      const m12 = jx1 * jy1 + jx2 * jy2;
      const m22 = jy1 * jy1 + jy2 * jy2 + damping ** 2;
      const det = m11 * m22 - m12 * m12;
      // Multiply Jᵀ by the inverse of JJᵀ + λ²I.
      matrix = transpose.map(([x, y]) => [(x * m22 - y * m12) / det, (y * m11 - x * m12) / det]);
      symbol = 'J<sup>T</sup>(JJ<sup>T</sup> + λ<sup>2</sup>I)<sup>−1</sup>';
    } else if (Math.abs(determinant) < 1e-10) {
      // At a singular pose J has rank one, so J⁺ = Jᵀ / ‖J‖²_F.
      symbol = inverse ? 'J<sup>−1</sup>' : 'J<sup>+</sup>';
      if (!inverse) {
        const normSquared = jx1 ** 2 + jx2 ** 2 + jy1 ** 2 + jy2 ** 2;
        matrix = transpose.map((row) => row.map((entry) => entry / normSquared));
      }
    } else {
      matrix = [
        [jy2 / determinant, -jx2 / determinant],
        [-jy1 / determinant, jx1 / determinant],
      ];
      symbol = inverse ? 'J<sup>−1</sup>' : 'J<sup>+</sup> = J<sup>−1</sup>';
    }
    return { matrix, symbol };
  }

  function rrmcLab(panel) {
    const withDamping = panel.hasAttribute('data-damping');
    const initialOffsets = withDamping ? { x: 15, y: 0 } : { x: -4, y: 26 };
    const offsets = ['x', 'y']
      .map(
        (
          name,
        ) => `<label class="slider"><span>${label('Offset', 'Posun')} <var class="axis">${name}</var> (cm)</span>
      <input type="range" name="${name}" min="-100" max="100" value="${initialOffsets[name]}">
      <span class="inline-math" data-offset="${name}" aria-hidden="true"></span></label>`,
      )
      .join('');
    const { ctx, output } = diagram(
      panel,
      label('RRMC · end-effector pose', 'RRMC · poloha a orientace konce paže'),
      label(
        'The green tip and its heading approach the orange target pose.',
        'Zelený konec paže se přibližuje k oranžovému cíli a natáčí se do jeho směru.',
      ),
      [],
      `${offsets}<label class="method"><span>${label('Method', 'Metoda')}</span><select name="method">
        <option value="inverse">${label('Inverse', 'Inverze')}</option>
        <option value="pinv">${label('Pseudoinverse', 'Pseudoinverze')}</option>
        <option value="transpose">${label('Transpose', 'Transpozice')}</option>
        <option value="scaled-transpose">${label('Scaled Transpose', 'Škálovaná transpozice')}</option>
        ${withDamping ? `<option value="dls" selected>DLS</option>` : ''}
      </select></label>
      ${
        withDamping
          ? `<label class="slider"><span>${inlineMath('<var>λ</var> (m/rad)')}</span>
        <input type="range" name="lambda" min="0" max="0.40" step="0.01" value="0">
        <span class="inline-math" data-value="lambda" aria-hidden="true"></span>
      </label>`
          : ''
      }
      <button type="button" name="step">${label('One step', 'Jeden krok')}</button>
      <button type="button" name="run"></button>
      <button type="button" name="reset">${label('Reset arm', 'Vrátit paži')}</button>`,
    );
    ctx.canvas.width = 480;
    ctx.canvas.height = 370;
    const pixelsPerMetre = 400;
    const project = ([x, y]) => [base[0] + pixelsPerMetre * x, base[1] - pixelsPerMetre * y];
    const fields = [...panel.querySelectorAll('[name=x], [name=y]')];
    const lambda = panel.querySelector('[name=lambda]');
    const lambdaValue = panel.querySelector('[data-value=lambda]');
    const method = panel.querySelector('select');
    const run = panel.querySelector('[name=run]');
    const step = panel.querySelector('[name=step]');
    const lengths = [0.45, 0.38];
    const dt = 0.1; // seconds per control step
    const angles = [0, 60]; // degrees, as expected by planarArm
    const radians = Math.PI / 180;
    let wrist = 0; // rotation about the tip, in radians
    const tipHeading = () => (angles[0] + angles[1]) * radians + wrist;
    const wrapAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));
    let arm = planarArm(lengths, angles);
    // Centre the starting arm's bounding box once. The camera stays here.
    const initialTip = arm.points.at(-1);
    const base = [
      (ctx.canvas.width - pixelsPerMetre * initialTip[0]) / 2,
      (ctx.canvas.height + pixelsPerMetre * initialTip[1]) / 2,
    ];
    let anchor, heading, target, trail;
    let steps = 0;
    let jointSpeed = 0;
    let currentScale = null;
    let timer = null;
    let status = '';
    const singular = label('Singular pose · choose another method', 'Singulární poloha · zvolte jinou metodu');

    function pause() {
      clearInterval(timer);
      timer = null;
      run.textContent = label('Run', 'Spustit');
    }

    function draw() {
      const tip = arm.points.at(-1);
      if (lambda) {
        lambda.disabled = method.value !== 'dls';
        lambdaValue.textContent = number.format(lambda.valueAsNumber);
        lambda.setAttribute('aria-valuetext', lambdaValue.textContent + ' m/rad');
      }
      const distance = Math.hypot(target[0] - tip[0], target[1] - tip[1]);
      const turnError = Math.abs(wrapAngle(heading - tipHeading()));
      if (distance <= 0.005 && turnError <= radians) status = label('Target reached', 'Cíl dosažen');
      if (status) pause();
      run.disabled = step.disabled = Boolean(status);

      ctx.clearRect(0, 0, ctx.canvas.width, ctx.canvas.height);
      drawArmLinks(ctx, arm.points.map(project));
      line(ctx, trail.map(project), teal, 3);
      dot(ctx, ...project(tip), 5, teal);
      const origin = project(anchor);
      for (const [i, axis] of ['x', 'y'].entries()) {
        const a = heading + (i * Math.PI) / 2;
        const dx = 22 * Math.cos(a),
          dy = -22 * Math.sin(a);
        arrow(ctx, origin, [dx, dy], ink, 1.5);
        drawAxisLabel(ctx, axis, origin[0] + 1.65 * dx, origin[1] + 1.65 * dy);
      }
      const [x, y] = project(target);
      line(
        ctx,
        [
          [x - 6, y - 6],
          [x + 6, y + 6],
        ],
        orange,
        3,
      );
      line(
        ctx,
        [
          [x - 6, y + 6],
          [x + 6, y - 6],
        ],
        orange,
        3,
      );
      arrow(ctx, [x, y], [20 * Math.cos(heading), -20 * Math.sin(heading)], orange, 4);
      arrow(ctx, project(tip), [20 * Math.cos(tipHeading()), -20 * Math.sin(tipHeading())], teal, 2);
      output.innerHTML = [
        status,
        `${label('Step', 'Krok')} ${steps}`,
        `${label('Position error', 'Chyba polohy')} <span class="inline-math">${number.format(
          distance * 1000,
        )} mm</span>`,
        withDamping
          ? `${label('Elbow angle', 'Úhel lokte')} <span class="inline-math" data-elbow-angle>${number.format(
              angles[1],
            )}°</span>`
          : '',
        currentScale === null
          ? ''
          : `<span class="inline-math"><var>α</var> = ${signedDecimal(currentScale)}</span>`,
      ]
        .filter(Boolean)
        .join(' · ');
      if (withDamping) {
        output.insertAdjacentHTML(
          'beforeend',
          `<br>${label(
            'Total joint speed',
            'Celková rychlost kloubů',
          )} <span class="inline-math" data-joint-speed>${velocity.format(jointSpeed)} rad/s</span>`,
        );
      }
    }

    function setTarget() {
      pause();
      anchor = arm.points.at(-1);
      heading = tipHeading();
      const c = Math.cos(heading),
        s = Math.sin(heading);
      const localAxes = [
        [c, s],
        [-s, c],
      ];
      const [dx, dy] = fields.map((field) => field.valueAsNumber / 100);
      const requested = [anchor[0] + dx * c - dy * s, anchor[1] + dx * s + dy * c];
      // Reserve space for the cross and arrow. Keep an existing request visible
      // if the user redefines it from a new tip pose after a move.
      const bounds = [
        [(25 - base[0]) / pixelsPerMetre, (ctx.canvas.width - 25 - base[0]) / pixelsPerMetre],
        [(base[1] - ctx.canvas.height + 25) / pixelsPerMetre, (base[1] - 25) / pixelsPerMetre],
      ];
      const outside = requested.some((v, i) => v < bounds[i][0] || v > bounds[i][1]);
      const visible = outside
        ? requested.map((v, i) => Math.max(bounds[i][0] + 0.01, Math.min(bounds[i][1] - 0.01, v)))
        : requested;
      const values = localAxes.map(([ax, ay]) =>
        Math.round(100 * (ax * (visible[0] - anchor[0]) + ay * (visible[1] - anchor[1]))),
      );
      target = anchor.map((v, i) => v + (values[0] * localAxes[0][i] + values[1] * localAxes[1][i]) / 100);
      // Slide along one local axis until this target meets a view edge.
      fields.forEach((field, axis) => {
        let min = -Infinity,
          max = Infinity;
        localAxes[axis].forEach((direction, i) => {
          if (Math.abs(direction) < 1e-10) return;
          const limits = bounds[i].map((edge) => values[axis] + (100 * (edge - target[i])) / direction);
          min = Math.max(min, Math.min(...limits));
          max = Math.min(max, Math.max(...limits));
        });
        field.min = Math.ceil(min - 1e-9);
        field.max = Math.floor(max + 1e-9);
        field.value = values[axis];
        panel.querySelector(`[data-offset="${field.name}"]`).textContent = field.value;
        field.setAttribute('aria-valuetext', field.value + ' cm');
      });
      trail = [anchor];
      steps = 0;
      jointSpeed = 0;
      currentScale = null;
      status = '';
      draw();
    }

    function advance() {
      const tip = arm.points.at(-1);
      const [ex, ey] = target.map((value, i) => value - tip[i]);
      // Aim at the fixed target and slow down as the tip approaches it.
      const speedFactor = Math.min(4, 0.12 / Math.hypot(ex, ey));
      const angleError = wrapAngle(heading - tipHeading());
      const omega = Math.max(-1, Math.min(1, 4 * angleError));
      const scaled = method.value === 'scaled-transpose';
      const solver = method.value === 'dls' && lambda.valueAsNumber === 0 ? 'pinv' : method.value;
      const { matrix } = armMethod(arm.jacobian, scaled ? 'transpose' : solver, lambda?.valueAsNumber);
      if (!matrix) {
        jointSpeed = 0;
        status = singular;
      } else {
        let rates = matrix.map(([a, b]) => (a * ex + b * ey) * speedFactor);
        // The wrist rotates at the tip. Its position column is zero, and
        // the angular row of the full pose Jacobian is [1, 1, 1].
        if (scaled) {
          const d = matrix.map(([a, b]) => a * ex + b * ey + angleError);
          d.push(angleError);

          const [vx, vy] = arm.jacobian.map(([a, b]) => a * d[0] + b * d[1]);
          const turn = d[0] + d[1] + d[2];
          const squared = vx * vx + vy * vy + turn * turn;

          const optimalScale = squared > 1e-12 ? (ex * vx + ey * vy + angleError * turn) / squared : 0;
          const clampedScale = Math.min(0.6, optimalScale);
          currentScale =
            clampedScale < (currentScale ?? clampedScale)
              ? clampedScale
              : 0.7 * (currentScale ?? clampedScale) + 0.3 * clampedScale;

          rates = d.map((value) => (currentScale * value) / dt);
        } else {
          rates.push(omega - rates[0] - rates[1]);
          if (solver === 'pinv' && !armMethod(arm.jacobian, 'inverse').matrix) {
            // Remove motion along the full Jacobian's joint-space null vector.
            const row = arm.jacobian.reduce((a, b) => (Math.hypot(...a) > Math.hypot(...b) ? a : b));
            const nullVector = [row[1], -row[0], row[0] - row[1]];
            const projection =
              rates.reduce((sum, v, i) => sum + v * nullVector[i], 0) / Math.hypot(...nullVector) ** 2;
            nullVector.forEach((v, i) => {
              rates[i] -= v * projection;
            });
          }
        }
        const limit = Math.max(1, ...rates.map(Math.abs)); // cap joint speeds at 1 rad/s
        jointSpeed = Math.hypot(...rates) / limit;
        angles.forEach((angle, i) => {
          angles[i] = angle + (dt * rates[i]) / limit / radians;
        });
        wrist += (dt * rates[2]) / limit;
        arm = planarArm(lengths, angles);
        steps++;
        if (trail.length >= 2000) trail.shift();
        trail.push(arm.points.at(-1));
      }
      draw();
    }

    fields.forEach((field) => field.addEventListener('input', setTarget));
    lambda?.addEventListener('input', draw);
    method.addEventListener('change', () => {
      pause();
      currentScale = null;
      if (status === singular) status = '';
      draw();
    });
    step.addEventListener('click', advance);
    run.addEventListener('click', () => {
      if (timer !== null) return pause();
      run.textContent = label('Pause', 'Pozastavit');
      timer = setInterval(advance, 50);
    });
    panel.querySelector('[name=reset]').addEventListener('click', () => {
      angles.splice(0, 2, 0, 60);
      wrist = 0;
      arm = planarArm(lengths, angles);
      setTarget();
    });
    window.addEventListener('hashchange', pause);
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) pause();
    });
    setTarget();
  }

  function armLab(panel) {
    const adjustableSpeed = panel.dataset.lab === 'arm-inverse';
    const damped = panel.dataset.lab === 'arm-damped';
    const { ctx, output } = diagram(
      panel,
      label(
        `Planar arm · Link lengths ${inlineMath('0.45 m')} and ${inlineMath('0.38 m')}`,
        `Rovinné rameno · Délky článků ${inlineMath('0,45 m')} a ${inlineMath('0,38 m')}`,
      ),
      label(
        'A planar arm with arrows at the tip for the requested and achieved velocity.',
        'Rovinné rameno se šipkami požadované a výsledné rychlosti na jeho konci.',
      ),
      [
        [
          'target',
          adjustableSpeed
            ? label('Desired velocity along', 'Požadovaná rychlost ve směru') + ' <var class="axis">+x</var>'
            : label(`Requested ${inlineMath('+0.10 m/s')} along`, `Požadavek ${inlineMath('+0,10 m/s')} v ose`) +
              ' <var class="axis">x</var>',
        ],
        ['retreat', label('Achieved velocity', 'Výsledná rychlost')],
      ],
      `<label class="slider"><span>${label('Shoulder angle', 'Úhel ramene')}</span>
        <input type="range" name="shoulder" min="-20" max="20" value="0">
        <span class="inline-math" data-value="shoulder" aria-hidden="true"></span>
      </label>
      <label class="slider"><span>${label('Elbow angle', 'Úhel lokte')}</span>
        <input type="range" name="angle" min="0" max="120" value="${damped ? 5 : 60}">
        <span class="inline-math" data-value="angle" aria-hidden="true"></span>
      </label>
      ${
        adjustableSpeed
          ? `<label class="slider"><span>${label('Desired speed', 'Požadovaná rychlost')} (cm/s)</span>
        <input type="range" name="speed" min="0" max="10" value="1">
        <span class="inline-math" data-value="speed" aria-hidden="true"></span>
      </label>`
          : ''
      }
      <label class="method"><span>${label('Method', 'Metoda')}</span><select name="method">
        <option value="inverse">${label('Inverse', 'Inverze')}</option>
        <option value="pinv">${label('Pseudoinverse', 'Pseudoinverze')}</option>
        <option value="transpose">${label('Transpose', 'Transpozice')}</option>
        ${
          damped
            ? `<option value="dls" selected>${label('Damped least squares', 'Tlumené nejmenší čtverce')}</option>`
            : ''
        }
      </select></label>
      ${
        damped
          ? `<label class="slider"><span>${inlineMath('<var>λ</var> (m/rad)')}</span>
        <input type="range" name="lambda" min="0" max="0.40" step="0.01" value="0.10">
        <span class="inline-math" data-value="lambda" aria-hidden="true"></span>
      </label>`
          : ''
      }`,
    );

    panel.classList.add('arm-lab');
    panel.querySelector('.controls').insertAdjacentHTML(
      'beforebegin',
      `
      <div class="arm-matrices">
        <div data-matrix="jacobian"></div>
        <div data-matrix="method"></div>
      </div>`,
    );
    const angle = panel.querySelector('[name=angle]');
    const shoulder = panel.querySelector('[name=shoulder]');
    const method = panel.querySelector('[name=method]');
    const lambda = panel.querySelector('[name=lambda]');
    const angleValue = panel.querySelector('[data-value=angle]');
    const shoulderValue = panel.querySelector('[data-value=shoulder]');
    const lambdaValue = panel.querySelector('[data-value=lambda]');
    const jacobianReadout = panel.querySelector('[data-matrix=jacobian]');
    const methodReadout = panel.querySelector('[data-matrix=method]');
    const l1 = 0.45;
    const l2 = 0.38;
    const speed = panel.querySelector('[name=speed]');
    const speedValue = panel.querySelector('[data-value=speed]');
    const arrowScale = 2500;

    function draw() {
      const target = speed ? speed.valueAsNumber / 100 : 0.1;
      if (speed) {
        speedValue.textContent = speed.value;
        speed.setAttribute('aria-valuetext', `${speed.value} cm/s`);
      }
      const shoulderAngle = shoulder.valueAsNumber;
      const { points, jacobian } = planarArm([l1, l2], [shoulderAngle, angle.valueAsNumber]);
      const [[jx1, jx2], [jy1, jy2]] = jacobian;
      const projected = points.map(([x, y]) => [116 + 245 * x, 190 - 245 * y]);
      const tip = projected.at(-1);
      ctx.clearRect(0, 0, 600, 276);
      arrow(ctx, [40, 233], [40, 0], '#718a9a', 2);
      arrow(ctx, [40, 233], [0, -40], '#718a9a', 2);
      drawAxisLabel(ctx, 'x', 94, 233);
      drawAxisLabel(ctx, 'y', 40, 179);
      drawArmLinks(ctx, projected);

      const angleText = `${angle.value}°`;
      angleValue.textContent = angleText;
      const shoulderText = String(shoulderAngle).replace('-', '−') + '°';
      shoulderValue.textContent = shoulderText;
      shoulder.setAttribute('aria-valuetext', shoulderText);
      angle.setAttribute('aria-valuetext', angleText);
      renderMatrix(jacobianReadout, label('Jacobian', 'Jakobián'), 'J', jacobian);

      const { matrix, symbol } = armMethod(jacobian, method.value, lambda?.valueAsNumber);
      if (lambda) {
        const dampingText = number.format(lambda.valueAsNumber);
        lambdaValue.textContent = dampingText;
        lambda.setAttribute('aria-valuetext', `${dampingText} m/rad`);
        lambda.disabled = method.value !== 'dls';
      }
      // The requested Cartesian velocity is [target, 0].
      arrow(ctx, tip, [arrowScale * target, 0], orange, 5, true);
      if (matrix) {
        const [q1, q2] = matrix.map((row) => row[0] * target);
        const vx = jx1 * q1 + jx2 * q2;
        const vy = jy1 * q1 + jy2 * q2;
        const error = Math.hypot(vx - target, vy);
        arrow(ctx, tip, [arrowScale * vx, -arrowScale * vy], teal, 2);
        renderMatrix(methodReadout, '', symbol, matrix);
        const shoulderRate = inlineMath(`${signedDecimal(q1)} rad/s`);
        const elbowRate = inlineMath(`${signedDecimal(q2)} rad/s`);
        const norm = inlineMath(`${number.format(Math.hypot(q1, q2))} rad/s`);
        const velocityError = inlineMath(`${velocity.format(error)} m/s`);
        output.innerHTML =
          `${label('Shoulder', 'Rameno')} ${shoulderRate} · ${label('Elbow', 'Loket')} ${elbowRate}\n` +
          `${label('Joint-rate norm', 'Norma rychlostí kloubů')} ${norm} · ` +
          `${label('Velocity error', 'Chyba rychlosti')} ${velocityError}`;
      } else {
        methodReadout.innerHTML = `<div class="matrix-label">${inlineMath(`<var>${symbol}</var>`)}</div>
          <span>${label('Undefined', 'Není definována')}</span>`;
        output.textContent = label(
          'The straight arm has a singular Jacobian. Pseudoinverse gives the closest reachable velocity.',
          'Jakobián natažené paže je singulární. Pseudoinverze najde nejbližší dosažitelnou rychlost.',
        );
      }
      dot(ctx, ...tip, 6, ink);
    }

    angle.addEventListener('input', draw);
    shoulder.addEventListener('input', draw);
    lambda?.addEventListener('input', draw);
    speed?.addEventListener('input', draw);
    method.addEventListener('change', draw);
    draw();
  }

  document.querySelectorAll('[data-lab]').forEach((panel) => {
    if (panel.dataset.lab === 'skin') skinLab(panel);
    else if (panel.dataset.lab === 'retreat') retreatLab(panel);
    else if (panel.dataset.lab === 'ball-drop') ballDropLab(panel);
    else if (panel.dataset.lab === 'simulator-drop') simulatorDropLab(panel);
    else if (panel.dataset.lab === 'arm') jacobianLab(panel);
    else if (panel.dataset.lab === 'manipulability') manipulabilityLab(panel);
    else if (panel.dataset.lab === 'arm-rrmc') rrmcLab(panel);
    else armLab(panel);
  });

  document.querySelectorAll('[data-skin-compare]').forEach((figure) => {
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
