import {
  axis,
  buildDeck,
  definitions,
  equation as eq,
  exerciseBrief,
  externalLink,
  inlineMath,
  pythonBlock,
  question,
  steps as sequence,
} from '../build-deck.mjs';

const exercise = '../../../exercises/exercise_4';
const p = (text) => `<p>${text}</p>`;
const ask = (text) => `<aside>${text}</aside>`;
const lab = (name) => `<div class="lab" data-lab="${name}"></div>`;
const clip = (label, caption) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-4.jpg" aria-label="${label}">
    <source src="assets/exercise-4.webm" type="video/webm">
    <source src="assets/exercise-4.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;
const clipEn = clip(
  'Four simulator runs in which iCub moves away from falling balls',
  `Studio viewport · ${inlineMath('0.625×')} playback. Four runs in order. A ball falls toward the leg, then
    the arm. The last two runs combine the leg with one arm and then both arms.`,
);
const clipCs = clip(
  'Čtyři běhy simulátoru, ve kterých iCub uhýbá padajícím míčkům',
  `Záběr ze Studia · Přehrávání rychlostí ${inlineMath('0,625×')}. Čtyři pokusy za sebou. Míček padá nejdřív k
    noze, potom k paži. V posledních dvou pokusech padají míčky k noze a jedné paži, potom k noze a oběma
    pažím.`,
);
const photo = (path, alt, caption) => `<figure class="photo">
  <img src="${path}" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
const code = (source, caption) => `<figure class="photo snippet">
  ${pythonBlock(source)}
  <figcaption>${caption}</figcaption>
</figure>`;
const skinPair = (part, lang, before, active) => `<figure class="photo" data-skin-compare>
  <img src="assets/skin-${part}-before.jpg" alt="${before}">
  <img src="assets/skin-${part}-active.jpg" alt="${active}" hidden>
  <figcaption>
    <span aria-live="polite">${lang === 'cs' ? 'Před pádem míčku' : 'Before the drop'}</span>
    <button type="button">${lang === 'cs' ? 'Ukázat dotyk' : 'Show contact'}</button>
  </figcaption>
</figure>`;
const armEn = skinPair(
  'r_forearm',
  'en',
  'Ball above the right forearm, with blue sensors on the arm',
  'Red sensors just below the ball on the right forearm',
);
const armCs = skinPair(
  'r_forearm',
  'cs',
  'Míček nad pravým předloktím, čidla na předloktí jsou modrá',
  'Červená čidla přímo pod míčkem na pravém předloktí',
);
const legEn = skinPair(
  'l_lower_leg',
  'en',
  'Ball above the raised left shin, with blue sensors on the leg',
  'Red sensors where the ball touches the left shin',
);
const legCs = skinPair(
  'l_lower_leg',
  'cs',
  'Míček nad zvednutou levou holení, čidla na noze jsou modrá',
  'Červená čidla na levé holeni v místě dotyku s míčkem',
);
const shelfEn = photo(
  'assets/shelf-contact.jpg',
  'iCub reaches for an orange cup. Red dots beneath its forearm mark where it touches the shelf edge.',
  'pyCub simulator · The red dots show where iCub felt the shelf.',
);
const shelfCs = photo(
  'assets/shelf-contact.jpg',
  'iCub sahá po oranžovém hrnku. Červené tečky zespodu na předloktí ukazují, kde se dotýká hrany police.',
  'Simulátor pyCub · Červené tečky ukazují, kde iCub ucítil dotyk police.',
);
const graspEn = photo(
  'assets/grasp-approach.jpg',
  'Close-up of iCub’s open hand reaching for a green ball on a table',
  'pyCub Studio · iCub reaches for the ball',
);
const graspCs = photo(
  'assets/grasp-approach.jpg',
  'Detail otevřené ruky iCuba nad zeleným míčkem na stole',
  'pyCub Studio · iCub sahá po míčku',
);
const guidanceScenes = (guideAlt, guideCaption, posterAlt, posterCaption) => `<div class="guidance-scenes">
${[
  photo('assets/touch-guidance.jpg', guideAlt, guideCaption),
  photo('assets/holding-poster.jpg', posterAlt, posterCaption),
]
  .map((figure) => figure.replace(/^/gm, '  '))
  .join('\n')}
</div>`;
const posterEn = guidanceScenes(
  'A person touches iCub’s forearm. The sensors under their fingers light up red.',
  'In the simulator, a person guides iCub’s arm by touch.',
  'iCub presses one hand against a poster while the person applies tape to its top edge.',
  'iCub holds the poster against the wall while the person tapes it up.',
);
const posterCs = guidanceScenes(
  'Člověk se dotýká iCubova předloktí. Čidla pod jeho prsty svítí červeně.',
  'V simulátoru člověk dotykem navádí iCubovu paži.',
  'iCub přitlačuje plakát rukou ke stěně, zatímco člověk lepí pásku na jeho horní okraj.',
  'iCub drží plakát u stěny, zatímco ho člověk přilepuje.',
);
const robotSkin = externalLink('Cheng et al. [2019]', 'https://ieeexplore.ieee.org/abstract/document/8812712');
const tactileSearch = externalLink(
  'Bartunek et al. [2026]',
  'https://ieeexplore.ieee.org/abstract/document/11697315',
);
const gamePaper = 'https://ieeexplore.ieee.org/abstract/document/10758235';
const LiReview = externalLink('Li et al. [2020]', 'https://ieeexplore.ieee.org/document/9136877');
const whitney = externalLink('Whitney [1969]', 'https://doi.org/10.1109/TMMS.1969.299896');
const buss = externalLink('Buss [2009]', 'https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/iksurvey.pdf');
const wampler = externalLink('Wampler [1986]', 'https://doi.org/10.1109/TSMC.1986.289285');
const yoshikawa = externalLink('Yoshikawa [1985]', 'https://doi.org/10.1177/027836498500400201');

const jointRates = `<mover accent="true"><mi class="vector" mathvariant="normal">q</mi><mo>˙</mo></mover>`;
const retreatVelocity = `<msub><mi class="vector" mathvariant="normal">v</mi><mi>d</mi></msub>`;
const retreatEquation = eq(`${retreatVelocity}<mo>=</mo><mo>−</mo><mi>s</mi>
<mover accent="true"><mi class="vector" mathvariant="normal">n</mi><mo>^</mo></mover>`);
const jacobian = eq(`<mi class="vector" mathvariant="normal">v</mi><mo>=</mo><mi>J</mi>
<mo>(</mo><mi class="vector" mathvariant="normal">q</mi><mo>)</mo>${jointRates}`);
const transposedJacobian = `<msup><mi>J</mi><mi mathvariant="normal">T</mi></msup>`;
const tipForce = inlineMath('<var class="vector">F</var>');
const jointTorque = inlineMath('<var class="vector">τ</var>');
const forceToTorque = eq(
  `<msup><mi class="vector" mathvariant="normal">τ</mi><mi mathvariant="normal">T</mi></msup>${jointRates}
  <mo>=</mo><msup><mi class="vector" mathvariant="normal">F</mi><mi mathvariant="normal">T</mi></msup>
  <mo>(</mo><mi>J</mi>${jointRates}<mo>)</mo><mo>⇒</mo>
  <mi class="vector" mathvariant="normal">τ</mi><mo>=</mo>${transposedJacobian}
  <mi class="vector" mathvariant="normal">F</mi>`,
);
const expandedPseudoinverse = `${transposedJacobian}<msup><mrow><mo>(</mo>
  <mi>J</mi>${transposedJacobian}<mo>)</mo></mrow><mrow><mo>−</mo><mn>1</mn></mrow></msup>`;
const pseudoinverseEn = `The expanded form of the Moore–Penrose pseudoinverse applies when the rows of ${inlineMath(
  '<var>J</var>',
)} are linearly independent.`;
const pseudoinverseCs = `Rozepsaný tvar Mooreovy–Penroseovy pseudoinverze platí, pokud jsou řádky matice
  ${inlineMath('<var>J</var>')} lineárně nezávislé.`;
const rateMethods = (lang, includeScaled = false) => {
  const methods = [
    [lang === 'cs' ? 'Inverze' : 'Inverse', '<msup><mi>J</mi><mrow><mo>−</mo><mn>1</mn></mrow></msup>'],
    [lang === 'cs' ? 'Pseudoinverze' : 'Pseudoinverse', '<msup><mi>J</mi><mo>+</mo></msup>', expandedPseudoinverse],
    [lang === 'cs' ? 'Transpozice' : 'Transpose', transposedJacobian],
  ];
  if (includeScaled)
    methods.push([lang === 'cs' ? 'Škálovaná transpozice' : 'Scaled Transpose', `<mi>α</mi>${transposedJacobian}`]);
  return eq(
    `<mtable columnalign="left left">${methods
      .map(
        ([name, ...operators]) =>
          `<mtr><mtd><mtext>${name}</mtext></mtd><mtd>${jointRates}${operators
            .map((operator) => `<mo>=</mo>${operator}${retreatVelocity}`)
            .join('')}</mtd></mtr>`,
      )
      .join('')}</mtable>`,
  );
};
const optimalTransposeScale = eq(`
  <msub><mi>α</mi><mo>∗</mo></msub><mo>=</mo><mfrac>
    <msup><mrow><mo>‖</mo>${transposedJacobian}<mi class="vector" mathvariant="normal">e</mi>
      <mo>‖</mo></mrow><mn>2</mn></msup>
    <msup><mrow><mo>‖</mo>
      <mi>J</mi>${transposedJacobian}<mi class="vector" mathvariant="normal">e</mi><mo>‖</mo></mrow><mn>2</mn></msup>
  </mfrac>`);
const dampedRates = eq(
  `<munder><mi>min</mi>${jointRates}</munder><mspace width=".2em"/>
<msup><mrow><mo>‖</mo><mi>J</mi>${jointRates}<mo>−</mo>${retreatVelocity}<mo>‖</mo></mrow><mn>2</mn></msup>
<mo>+</mo><msup><mi>λ</mi><mn>2</mn></msup><msup><mrow><mo>‖</mo>${jointRates}<mo>‖</mo></mrow><mn>2</mn></msup>`,
  `${jointRates}<mo>=</mo><msup><mi>J</mi><mi mathvariant="normal">T</mi></msup>
<msup><mrow><mo>(</mo><mi>J</mi><msup><mi>J</mi><mi mathvariant="normal">T</mi></msup>
  <mo>+</mo><msup><mi>λ</mi><mn>2</mn></msup><mi>I</mi><mo>)</mo></mrow><mrow><mo>−</mo><mn>1</mn></mrow></msup>
${retreatVelocity}<mspace width="1em"/><mo stretchy="false">(</mo><mi>λ</mi><mo>&gt;</mo><mn>0</mn>
  <mo stretchy="false">)</mo>`,
);

const university = [
  [
    'Exercise 4',
    'Reactive control and <em>robotic skins</em>',
    [
      p(
        'iCub uses its artificial skin to decide which limb should move and in which direction. Exercise 4 ' +
          'turns that decision into joint velocities with resolved-rate motion control (RRMC).',
      ),
      ask(
        'Watch the four runs. Which limb moves when the first ball reaches it? What changes when several ' +
          'balls fall?',
      ),
    ],
    clipEn,
  ],
  [
    'Feedback loop',
    'React to the latest sensor reading',
    [
      p(
        'A falling ball can reach different links at different times. Each time the tester observes a new ' +
          'simulation step, <code>RRMC.process()</code> reads the current skin data and decides what to ' +
          'command.',
      ),
      p(
        `<b>Resolved-Rate Motion Control (RRMC)</b> converts the desired Cartesian velocity of a point into
          joint rates at the current pose. As the limb moves, the same joint rates can produce a different
          Cartesian velocity. ${whitney}`,
      ),
    ],
    sequence(
      [
        'Read the active taxels and current joint configuration.',
        'Choose a retreat velocity and convert it into joint rates.',
        'Send the command. The tester advances physics and the skin is sampled again.',
      ],
      'One cycle of reactive control',
    ),
  ],
  [
    'Skin in the simulator',
    'Which taxels detect the ball?',
    [
      p(
        'Each dot is one simulated skin sensor, or <b>taxel</b>. Select <b>Show contact</b> to see which taxels ' +
          'turned red when the ball reached iCub’s right forearm.',
      ),
      question(
        'Where do the active taxels appear?',
        'They form a patch just below the ball. The controller can use their positions to estimate where the ' +
          'ball was detected.',
      ),
    ],
    armEn,
  ],
  [
    'Skin in the simulator',
    'A different link detects the ball',
    [
      p(
        'In a separate run, the ball lands on the raised left shin. Select <b>Show contact</b> to see where ' +
          'the red patch appears this time.',
      ),
      question(
        'Which link should the controller respond to in this run?',
        'The left lower leg. Its taxels give the controller a local measurement on that link.',
      ),
    ],
    legEn,
  ],
  [
    'Why robots use skin',
    'Locate contact outside the camera’s view',
    [
      p(
        `Robot skin pinpoints contact even outside the camera’s view. When iCub’s forearm touches the shelf,
          the controller can use that location to stop, retreat, or change its path. ${robotSkin}`,
      ),
      p(
        `Touch can also guide a search in darkness. In one experiment, a robot swept its arm across a tabletop
          and used contact with its skin to locate objects before grasping them. ${tactileSearch}`,
      ),
    ],
    shelfEn,
  ],
  [
    'Why robots use skin',
    'Adjust a grasp while holding an object',
    [
      p(
        'A camera can guide the hand toward an object. Once the fingers enclose it, the contact surfaces may ' +
          'be hidden. Fingertip sensors can measure contact pressure, and some can detect the start of slip.',
      ),
      question(
        'What can the controller do when an object begins to slip?',
        'It can increase the grip force a little or change the grasp. For a fragile object, the force must ' +
          'also stay below what would damage it.',
      ),
      p(`Tactile information review · ${LiReview}`),
    ],
    graspEn,
  ],
  [
    'Human–robot interaction',
    'Guide a robot through touch',
    [
      p(
        'In a guidance mode, pressure on an arm’s skin gives the controller an input. In the poster ' +
          'experiment, a person used that input to move the robot’s hand along the wall to the desired ' +
          'position.',
      ),
      question(
        'Why does the robot need to know what task it is doing?',
        'During guidance, the controller can follow a touch. During an automatic motion, an unexpected touch ' +
          'could instead prompt it to pause.',
      ),
      p(
        `People can also play games with robots. In a tabletop game, iCub used vision, proximity, and touch to
          adjust its arm movements when a human player reached across the table ·
          ${externalLink('Rozlivek et al. [2025]', gamePaper)}`,
      ),
    ],
    posterEn,
  ],
  [
    'Skin processing',
    'Find one contact per touched link',
    [
      p(
        'A taxel is a skin sensing point. In pyCub, rays extend outward from each taxel, perpendicular to the ' +
          'skin. This direction is its <b>normal</b>. For each link, <code>activated_skin_points</code> and ' +
          '<code>activated_skin_normals</code> contain matching world-frame entries at the same indices.',
      ),
      p(
        'Group nearby active points <b>on each link</b>, for example by connecting points within a distance ' +
          'threshold suited to taxel spacing. Keep the largest connected group by taxel count.',
      ),
      question(
        'Activate both patches. Which cluster wins?',
        'Cluster A has six active taxels and B has three. Use the indices of A to select both the points and ' +
          'their corresponding normals.',
      ),
    ],
    lab('skin'),
  ],
  [
    'Retreat velocity',
    'Move against the skin normal',
    [
      p(
        `Use the centroid (average position) of the selected cluster as a representative point ${inlineMath(
          '<var class="vector">p</var>',
        )}. Average its outward normals and normalize the result to get ${inlineMath(
          '<var class="vector">n̂</var>',
        )}. Check the norm before dividing.`,
      ),
      retreatEquation,
      p(
        `The minus sign reverses the normal so the robot moves away from the obstacle. The retreat speed
          ${inlineMath('<var>s</var>')} is measured in metres per second (${inlineMath('m/s')}). Express the
          velocity and the Jacobian in a common frame.`,
      ),
      definitions('en', [
        [
          inlineMath('<var class="vector">p</var>'),
          'Mean position of the active points, in metres in a common frame.',
        ],
        [
          inlineMath('<var class="vector">n̂</var>'),
          'Unit vector along their average outward normal. The hat denotes length 1.',
        ],
        [
          inlineMath('<var class="vector">v</var><sub><var>d</var></sub>'),
          `Desired retreat velocity vector, in ${inlineMath('m/s')}.`,
        ],
        [inlineMath('<var>s</var>'), `Magnitude of the desired retreat velocity, in ${inlineMath('m/s')}.`],
      ]),
      question(
        'Which arrow should iCub follow?',
        'Follow the green retreat arrow, opposite the outward normal. Reversing the sign sends the limb ' +
          'toward the ball.',
      ),
    ],
    lab('skin'),
  ],
  [
    'Differential kinematics',
    'The Jacobian depends on the pose',
    [
      jacobian,
      p(
        `The <b>Jacobian</b> has one row per velocity component and one column per joint. With ${inlineMath(
          '<var>n</var>',
        )} joints, its size depends on what you measure at the tip.`,
      ),
      `<ul>
  <li><b>2D position:</b> ${inlineMath('2 × <var>n</var>')}, for ${axis('x')} and ${axis('y')}. Start with ${inlineMath(
    '2 × 2',
  )} and add joints to see the matrix gain columns.</li>
  <li><b>3D position:</b> ${inlineMath('3 × <var>n</var>')}, for ${axis('x')}, ${axis('y')}, and ${axis(
    'z',
  )}. A six-joint arm gives a ${inlineMath('3 × 6')} matrix.</li>
  <li><b>3D position and orientation:</b> ${inlineMath('6 × <var>n</var>')}. The geometric Jacobian
    adds three angular-velocity rows.</li>
</ul>`,
      definitions('en', [
        [
          inlineMath('<var class="vector">p</var>, <var class="vector">v</var>'),
          'Position and linear velocity of the point in a fixed frame.',
        ],
        [
          inlineMath('<var class="vector">q</var>, <var class="vector">q̇</var>'),
          `Joint angles and their rates of change in ${inlineMath('rad/s')}. A dot above a symbol means a time
            derivative.`,
        ],
        [
          inlineMath('<var>J</var>(<var class="vector">q</var>), <var>J</var><sub><var>ij</var></sub>'),
          `Jacobian matrix at the current angles. Entry ${inlineMath(
            '<var>i</var>, <var>j</var>',
          )} is how much coordinate ${inlineMath(
            '<var>p</var><sub><var>i</var></sub>',
          )} changes per small change in joint angle ${inlineMath(
            '<var>q</var><sub><var>j</var></sub>',
          )}, with other joints fixed. The symbol ${inlineMath('∂')} marks this partial derivative.`,
        ],
      ]),
    ],
    lab('arm'),
  ],
  [
    'Joint velocities',
    'Move the tip to the right',
    [
      p(`Try a ${inlineMath('1 cm/s')} target with a bent elbow, then a straight arm.`),
      rateMethods('en'),
      p(pseudoinverseEn),
      question(
        'What did you notice while playing with the plot?',
        'The inverse and pseudoinverse hit the velocity target in most poses. Only at the singularity, where ' +
          'the two links line up, does the pseudoinverse miss the rightward target. There the inverse is ' +
          'undefined. The transpose is defined in every pose, but it cannot hit the velocity target in ' +
          'this given example.',
      ),
      question(
        'What is a singularity?',
        'A singularity is a pose where the tip loses a direction of movement or rotation. When joints ' +
          'align—like a fully straight arm or lined-up wrist axes—they effectively overlap in what they can do. ' +
          'At that instant, no combination of joint speeds can move or turn the tip in the lost direction.',
      ),
      definitions('en', [
        [
          inlineMath('<var class="vector">q̇</var>, <var class="vector">v</var><sub><var>d</var></sub>'),
          `Shoulder and elbow angular velocities (${inlineMath('rad/s')}), and the desired tip velocity in the
            plot frame (${inlineMath('m/s')}).`,
        ],
        [
          inlineMath('<var>J</var><sup>−1</sup>, <var>J</var><sup>+</sup>, <var>J</var><sup>T</sup>'),
          'The inverse, pseudoinverse and transpose of the Jacobian.',
        ],
      ]),
    ],
    lab('arm-inverse'),
  ],
  [
    'RRMC',
    'Move to a target pose',
    [
      p(`RRMC converts the desired velocity into joint rates at each pose. ${pseudoinverseEn}`),
      rateMethods('en', true),
      p(
        `Set the target relative to the tip. Move along the tool with ${axis('x')} or to its left with
          ${axis('y')}. The target keeps the tip’s starting direction. Choose One step or Run to move the
          green tip toward the orange target.`,
      ),
      question(
        'What changes at each step?',
        'The target stays fixed. The controller measures the remaining position and angle errors, recomputes ' +
          'the Jacobian, and updates the shoulder, elbow and wrist.',
      ),
    ],
    `<div>
    ${lab('arm-rrmc')}
    ${question(
      'What differences did you notice?',
      'Inverse and Pseudoinverse move the tip almost in a straight line. Transpose follows a more curved path ' +
        'and takes more steps to reach the target.',
    )}
    ${question(
      'There is also Scaled Transpose. What do you think it is?',
      `For linear tip velocity, the inverse and pseudoinverse give joint rates in ${inlineMath('rad/s')}
        directly. Multiplying by the transpose gives ${inlineMath('m<sup>2</sup>/(rad·s)')}, so the scale
        ${inlineMath('<var>α</var>')} needs units of ${inlineMath('(rad/m)<sup>2</sup>')} to give
        ${inlineMath('rad/s')}. In the plot, ${inlineMath('<var class="vector">e</var>')} contains the
        remaining position and heading errors. Along the transpose direction, the scale that minimizes the
        predicted squared error after one step is`,
      optimalTransposeScale,
    )}
  </div>`,
  ],
  [
    'Force control & statics',
    'When would you use the transpose?',
    [
      p(
        `To hold a poster against a wall, iCub commands the force ${tipForce} (N) exerted by its hand. Power
          balance maps it to joint torques ${jointTorque} (${inlineMath('N·m')}), even at a singularity. These
          are contact torques; gravity is excluded.`,
      ),
      forceToTorque,
      p(
        `The power equation uses any imagined joint velocity ${inlineMath('<var class="vector">q̇</var>')},
          with hand velocity
          ${inlineMath('<var class="vector">v</var> = <var>J</var><var class="vector">q̇</var>')}, even when
          the arm is at rest.`,
      ),
      question(
        'How does the transpose behave in position control?',
        'For position control, the transpose can also be a useful simple approximation. If ' +
          'orientation is less important, an arm with more than three independent joint degrees of ' +
          'freedom can have several ways to reach a 3D position. The result still depends on the pose ' +
          'and gain, and convergence can be slow near singularities.',
      ),
    ],
    `<div>
    ${photo(
      'assets/holding-poster.jpg',
      'iCub holds a poster against a wall while a person tapes it up.',
      'The wall pushes back on the hand. The required joint torques depend on the arm’s pose.',
    )}
  </div>`,
  ],
  [
    'Damped least squares',
    'Trade velocity accuracy for smaller joint rates',
    [
      dampedRates,
      p(
        `Use a linear solve for the parenthesized system. The gain becomes
          ${inlineMath('<var>σ</var>/(<var>σ</var><sup>2</sup> + <var>λ</var><sup>2</sup>)')}. Damped least
          squares is useful when stability near a singularity matters more than exact velocity tracking.`,
      ),
      definitions('en', [
        [
          inlineMath('<var class="vector">q̇</var>, <var class="vector">v</var><sub><var>d</var></sub>'),
          `Joint angular velocities in ${inlineMath('rad/s')} and desired Cartesian retreat velocity in
            ${inlineMath('m/s')}.`,
        ],
        [
          inlineMath('<var>J</var>, <var>J</var><sup>T</sup>, <var>I</var>'),
          `Jacobian, its transpose, and the identity matrix (ones on the diagonal).
          Superscript ${inlineMath('−1')} means ` +
            'matrix inverse.',
        ],
        [
          inlineMath('<var>λ</var>, <var>σ</var>'),
          `Damping and a singular value of ${inlineMath('<var>J</var>')}, both in ${inlineMath('m/rad')} here. The
            ${inlineMath('<var>λ</var>')} slider sets the cost of large joint rates.`,
        ],
        [
          inlineMath('min, ‖…‖'),
          'Choose the rates that minimize the sum of squared lengths. The two lengths measure velocity error ' +
            'and joint-rate magnitude.',
        ],
      ]),
      question(
        'How does this relate to the pseudoinverse?',
        `As damping approaches zero, the damped solution approaches the pseudoinverse solution. Set ${inlineMath(
          '<var>λ</var> = 0',
        )} and switch between the two methods. Both give the same joint rates, even with the arm fully straight.`,
      ),
      question(
        'Which method do you think is used most often?',
        `It depends on the controller. Damped least squares is a common choice near a singularity because it
          keeps the joint speeds manageable as the arm straightens. ${buss}`,
      ),
    ],
    lab('arm-damped'),
  ],
  [
    'RRMC with damping',
    'What happens at full reach?',
    [
      p(
        `The orange target is ${inlineMath('15 cm')} ahead along the tool’s ${axis('x')} axis, about ${inlineMath(
          '2 cm',
        )} beyond the arm’s reach.`,
      ),
      p(
        `With ${inlineMath('<var>λ</var> = 0')}, select <b>Run</b> and watch the elbow as the arm straightens.
          Does the tip get any closer while the elbow flicks back and forth?`,
      ),
      ask(
        `Select <b>Reset arm</b>, set ${inlineMath(
          '<var>λ</var> = 0.10 m/rad',
        )}, and repeat. What happens to the total joint speed while the position error remains?`,
      ),
      question(
        'What does damping improve here?',
        `Both runs leave about ${inlineMath(
          '2 cm',
        )} of position error. Without damping, the elbow bends back and forth across ${inlineMath(
          '0°',
        )} on successive steps. With damping, it settles at full extension.`,
      ),
      question(
        'How would you know when to stop?',
        'Track the tip over several steps. If it barely moves or keeps oscillating without getting closer to ' +
          'the goal, the controller can stop. Low manipulability near full extension is another clue. The arm ' +
          'can barely move its tip farther outward.',
      ),
    ],
    '<div class="lab" data-lab="arm-rrmc" data-damping></div>',
  ],
  [
    'Manipulability',
    'Which way can the tip move fastest?',
    [
      p(
        `The green shape is a <b>velocity manipulability ellipse</b>. It shows how easily the tip can move in
          each direction from this pose. ${yoshikawa}`,
      ),
      p(
        'Pick a direction from the centre of the ellipse. The farther its edge lies in that direction, the ' +
          'faster the tip can move that way.',
      ),
      ask(
        `Straighten the elbow to ${inlineMath('0°')}, then rotate the shoulder. Which direction of motion
          disappears?`,
      ),
      question(
        'How does this explain the previous slide?',
        'At full extension the ellipse collapses to a line perpendicular to the arm. The tip can still move ' +
          'sideways, but its instantaneous velocity along the arm is zero. This is why the tip stalled short of ' +
          'the outward target.',
      ),
    ],
    lab('manipulability'),
  ],
  [
    'pyCub API',
    'Get the Jacobian for a link',
    [
      p(
        'pyCub can calculate the Jacobian for a selected link. In Exercise 4, use the touched skin ' +
          'part as the end of its kinematic chain.',
      ),
      p(
        'The returned matrix maps joint rates to the link velocity; its columns follow the returned ' +
          'joint list. The first three rows describe linear velocity at the link origin.',
      ),
      ask(
        'Express the desired retreat velocity in the chain base frame before solving. The ' +
          'link-origin velocity approximates the velocity at the contact.',
      ),
    ],
    code(
      `skin_part = "r_forearm"
chain = self.get_body_part_from_skin_part(skin_part)

jac, joints = self.client.compute_jacobian(
    chain, end=skin_part
)
linear_jac = jac[:3, :]
# Columns correspond to joints in order`,
      'Example inside RRMC · Jacobian for the right forearm',
    ),
  ],
  [
    'Exercise 4 · Preview',
    'Observe the response to contact',
    [
      p(
        `Choose a scenario and play the simulator recording at ${inlineMath('0.625×')} speed. Each falling
          ball creates a separate contact task. Use these videos later to compare with your results.`,
      ),
      ask(
        'Compare <b>Leg and arm</b> with <b>Leg and both arms</b>. Check whether every contacted ' +
          'limb moves away and consider how the controller handles simultaneous contacts.',
      ),
      p(
        'In your controller, each active skin part must move against its contact normal. Watch all ' +
          'touched limbs, not just the first one to move.',
      ),
    ],
    lab('simulator-drop'),
  ],
  [
    'Exercise 4 · Assignment',
    'Make every touched limb retreat',
    [
      p(
        'Switch to Studio’s <b>Normal Mode</b> and open <b>Examples &amp; Exercises → Course Exercises (1–5) ' +
          '→ Exercise 4</b>. Implement <code>process()</code> in <code>RRMC</code> in ' +
          '<code>exercise_4.py</code> and keep those names. Use the client passed to <code>RRMC(client)</code>, ' +
          'leave gravity on and let the tester call <code>update_simulation()</code>.',
      ),
      p(
        'For each touched skin part, use one contact from its largest cluster of activated taxels (skin ' +
          'sensors). Use resolved-rate motion control to command joint velocities that move every touched part ' +
          'against its contact normal.',
      ),
      p(
        'Select <b>Run Exercise Tester</b>. Studio advances automatically through four scenarios. Assess ' +
          'success by watching whether every touched limb moves away.',
      ),
      p(`${exerciseBrief(4)} · <a href="${exercise}/exercise_4.py">Starter file</a>`),
    ],
    sequence(['Leg', 'Arm', 'Leg and arm', 'Leg and both arms'], 'Four scenarios to judge by observation'),
  ],
];

const universityCs = [
  [
    'Cvičení 4',
    'Reaktivní řízení a <em>robotická kůže</em>',
    [
      p(
        'iCub pomocí umělé kůže určuje, která končetina má uhnout a kam. Ve cvičení 4 převedete tento ' +
          'požadavek na rychlosti kloubů metodou RRMC (Resolved-Rate Motion Control).',
      ),
      ask(
        'Podívejte se na čtyři běhy. Která končetina se pohne, když k ní dopadne první míček? Co se změní, ' +
          'když padá více míčků?',
      ),
    ],
    clipCs,
  ],
  [
    'Zpětná vazba',
    'Reagujte na aktuální stav',
    [
      p(
        'Padající míček se může v různých okamžicích dotknout různých článků. Když tester zjistí nový krok ' +
          'simulace, metoda <code>RRMC.process()</code> načte aktuální údaje z kůže a určí povel.',
      ),
      p(
        `Metoda <b>Resolved-Rate Motion Control (RRMC)</b> převádí požadovanou kartézskou rychlost bodu na
          rychlosti kloubů v aktuální konfiguraci. Při pohybu končetiny mohou stejné kloubové rychlosti
          vyvolat jinou kartézskou rychlost. ${whitney}`,
      ),
    ],
    sequence(
      [
        'Načtěte aktivní taxely a aktuální polohy kloubů.',
        'Zvolte rychlost úhybu a převeďte ji na rychlosti kloubů.',
        'Odešlete povel. Tester posune simulaci a kůže změří nový stav.',
      ],
      'Jeden cyklus reaktivního řízení',
    ),
  ],
  [
    'Kůže v simulátoru',
    'Které taxely zaznamenají míček?',
    [
      p(
        'Každá tečka představuje jedno čidlo simulované kůže neboli <b>taxel</b>. Po kliknutí na <b>Ukázat dotyk</b> ' +
          'uvidíte, které taxely zčervenaly při dopadu míčku na pravé předloktí iCuba.',
      ),
      question(
        'Kde se objeví aktivní taxely?',
        'Tvoří skupinu těsně pod míčkem. Podle polohy těchto taxelů může regulátor odhadnout, kde kůže míček ' +
          'zaznamenala.',
      ),
    ],
    armCs,
  ],
  [
    'Kůže v simulátoru',
    'Míček zaznamená jiný link',
    [
      p(
        'V dalším pokusu dopadne míček na zvednutou levou holeň. Klikněte na <b>Ukázat dotyk</b> a všimněte ' +
          'si, kde se tentokrát objeví červené taxely.',
      ),
      question(
        'Který link má v tomto pokusu uhnout?',
        'Levá holeň. Její taxely regulátoru hlásí, kde se jí míček dotkl.',
      ),
    ],
    legCs,
  ],
  [
    'Proč robot potřebuje kůži',
    'Dotyk mimo záběr kamery',
    [
      p(
        `Robotická kůže určí místo dotyku i mimo záběr kamery. Když iCub zavadí předloktím o polici, regulátor
          podle místa dotyku může pohyb zastavit, uhnout nebo změnit dráhu. ${robotSkin}`,
      ),
      p(
        `Dotyk pomáhá hledat i ve tmě. V jednom pokusu robot pohyboval paží nad stolem a podle dotyků na kůži
          našel předměty, které pak uchopil. ${tactileSearch}`,
      ),
    ],
    shelfCs,
  ],
  [
    'Proč robot potřebuje kůži',
    'Upravte stisk i během držení',
    [
      p(
        'Kamera pomáhá navést ruku k předmětu. Jakmile ho prsty obemknou, místo dotyku může být skryté. Čidla ' +
          'v konečcích prstů mohou měřit tlak a některá poznají i začínající prokluz.',
      ),
      question(
        'Co může regulátor udělat, když předmět začne klouzat?',
        'Může trochu zesílit stisk nebo změnit úchop. Křehký předmět přitom nesmí sevřít tak silně, aby ho ' +
          'poškodil.',
      ),
      p(`Použití taktilní informace · ${LiReview}`),
    ],
    graspCs,
  ],
  [
    'Spolupráce člověka s robotem',
    'Vedení robota dotykem',
    [
      p(
        'V režimu vedení může regulátor využít tlak na čidla v kůži na paži jako pokyn k pohybu. Při věšení ' +
          'plakátu tak člověk navedl ruku robota podél stěny na správné místo.',
      ),
      question(
        'Proč při reakci na dotyk záleží na tom, co robot právě dělá?',
        'V režimu vedení může na dotyk reagovat pohybem podle pokynu. Při automatickém pohybu může po ' +
          'nečekaném dotyku zastavit.',
      ),
      p(
        `Lidé si s robotem mohou také zahrát. Při stolní hře iCub pomocí kamery, čidel přiblížení a dotyku
          upravoval pohyby paží, když spoluhráč sáhl přes stůl ·
          ${externalLink('Rozlivek et al. [2025]', gamePaper)}`,
      ),
    ],
    posterCs,
  ],
  [
    'Zpracování dat z kůže',
    'Najděte jeden kontakt na každém zasaženém článku',
    [
      p(
        'Taxel je snímací bod kůže. V pyCubu z taxelů vycházejí paprsky směrem ven, kolmo ke kůži. Tomuto ' +
          'směru říkáme <b>normála</b>. Pro každý článek jsou v <code>activated_skin_points</code> a ' +
          '<code>activated_skin_normals</code> na stejných indexech odpovídající body a normály ve světové ' +
          'soustavě.',
      ),
      p(
        'Seskupte blízké aktivní body <b>na každém článku zvlášť</b>. Můžete propojit body podle vzdálenosti ' +
          's prahem odpovídajícím rozestupu taxelů. Vyberte souvislý shluk s největším počtem taxelů.',
      ),
      question(
        'Aktivujte oba shluky. Který vyhraje?',
        'Shluk A má šest aktivních taxelů, B má tři. Podle indexů shluku A vyberte body i příslušné normály.',
      ),
    ],
    lab('skin'),
  ],
  [
    'Rychlost úhybu',
    'Pohybujte se proti směru normály',
    [
      p(
        `Bod ${inlineMath('<var class="vector">p</var>')} je průměrná poloha bodů ve shluku. Zprůměrujte
          jejich vnější normály a výsledek vydělte jeho délkou, pokud je nenulová. Získáte jednotkovou normálu
          ${inlineMath('<var class="vector">n̂</var>')}.`,
      ),
      retreatEquation,
      p(
        `Znaménko minus obrací směr normály. Rychlost úhybu má velikost ${inlineMath('<var>s</var>')},
          udávanou v metrech za sekundu (${inlineMath('m/s')}). Rychlost a jakobián vyjádřete ve stejné
          soustavě.`,
      ),
      definitions('cs', [
        [
          inlineMath('<var class="vector">p</var>'),
          'Průměrná poloha aktivních bodů v metrech ve společné soustavě.',
        ],
        [
          inlineMath('<var class="vector">n̂</var>'),
          'Jednotkový vektor ve směru průměrné vnější normály. Stříška označuje délku 1.',
        ],
        [
          inlineMath('<var class="vector">v</var><sub><var>d</var></sub>'),
          `Vektor požadované rychlosti úhybu, v ${inlineMath('m/s')}.`,
        ],
        [inlineMath('<var>s</var>'), `Velikost požadované rychlosti úhybu, v ${inlineMath('m/s')}.`],
      ]),
      question(
        'Kterou šipkou se má iCub řídit?',
        'Zelenou šipkou úhybu, proti vnější normále. Po obrácení znaménka by končetina mířila k míčku.',
      ),
    ],
    lab('skin'),
  ],
  [
    'Diferenciální kinematika',
    'Jakobián závisí na poloze kloubů',
    [
      jacobian,
      p(
        `<b>Jakobián</b> má jeden řádek pro každou složku rychlosti a jeden sloupec pro každý kloub.
          U paže s ${inlineMath('<var>n</var>')} klouby závisí jeho rozměry na tom, co na konci paže sledujeme.`,
      ),
      `<ul>
  <li><b>Poloha v rovině:</b> ${inlineMath('2 × <var>n</var>')} pro ${axis('x')} a ${axis(
    'y',
  )}. Začněte maticí ${inlineMath('2 × 2')} a přidávejte klouby. Sledujte, jak přibývají sloupce.</li>
  <li><b>Poloha v prostoru:</b> ${inlineMath('3 × <var>n</var>')} pro ${axis('x')}, ${axis('y')} a ${axis(
    'z',
  )}. Paže se šesti klouby má matici ${inlineMath('3 × 6')}.</li>
  <li><b>Poloha a orientace v prostoru:</b> ${inlineMath('6 × <var>n</var>')}. Geometrický jakobián
    přidává tři řádky pro úhlovou rychlost.</li>
</ul>`,
      definitions('cs', [
        [
          inlineMath('<var class="vector">p</var>, <var class="vector">v</var>'),
          'Poloha a lineární rychlost bodu v pevné soustavě.',
        ],
        [
          inlineMath('<var class="vector">q</var>, <var class="vector">q̇</var>'),
          `Úhly kloubů a jejich rychlosti v ${inlineMath('rad/s')}. Tečka nad symbolem značí derivaci podle času.`,
        ],
        [
          inlineMath('<var>J</var>(<var class="vector">q</var>), <var>J</var><sub><var>ij</var></sub>'),
          `Matice jakobiánu pro aktuální úhly. Prvek ${inlineMath(
            '<var>i</var>, <var>j</var>',
          )} udává změnu souřadnice ${inlineMath(
            '<var>p</var><sub><var>i</var></sub>',
          )} na malou změnu úhlu ${inlineMath(
            '<var>q</var><sub><var>j</var></sub>',
          )} při pevných ostatních kloubech. Znak ${inlineMath('∂')} označuje tuto parciální derivaci.`,
        ],
      ]),
    ],
    lab('arm'),
  ],
  [
    'Rychlosti kloubů',
    'Pohyb doprava',
    [
      p(`Zkuste rychlost ${inlineMath('1 cm/s')} s ohnutým i nataženým loktem.`),
      rateMethods('cs'),
      p(pseudoinverseCs),
      question(
        'Čeho jste si všimli při hraní s grafem?',
        'Inverze i pseudoinverze dosáhnou požadované rychlosti ve většině poloh. Pouze v singularitě, kdy oba ' +
          'články leží v jedné přímce, pseudoinverze nedokáže přesně dosáhnout požadované rychlosti doprava. ' +
          'Inverze v této poloze není definovaná. Transpozice je definovaná v každé poloze, ale v tomto ' +
          'příkladu požadované rychlosti nedosáhne.',
      ),
      question(
        'Co je singularita?',
        'Singularita je poloha, ve které se konec paže nemůže posouvat nebo otáčet v určitém směru. Když se ' +
          'paže úplně narovná nebo se osy kloubů v zápěstí dostanou do jedné přímky, některé klouby umožňují ' +
          'stejný pohyb. V tom okamžiku žádná kombinace kloubových rychlostí nedokáže konec paže posunout nebo ' +
          'otočit ve ztraceném směru.',
      ),
      definitions('cs', [
        [
          inlineMath('<var class="vector">q̇</var>, <var class="vector">v</var><sub><var>d</var></sub>'),
          `Úhlové rychlosti ramene a lokte (${inlineMath('rad/s')}) a požadovaná rychlost konce paže v
            soustavě grafu (${inlineMath('m/s')}).`,
        ],
        [
          inlineMath('<var>J</var><sup>−1</sup>, <var>J</var><sup>+</sup>, <var>J</var><sup>T</sup>'),
          'Inverze, pseudoinverze a transpozice jakobiánu.',
        ],
      ]),
    ],
    lab('arm-inverse'),
  ],
  [
    'RRMC',
    'Pohyb k cíli',
    [
      p(`RRMC v každé poloze převádí požadovanou rychlost na rychlosti kloubů. ${pseudoinverseCs}`),
      rateMethods('cs', true),
      p(
        `Nastavte cíl v soustavě nástroje. Posun ${axis('x')} vede podél nástroje a posun ${axis('y')} doleva.
          Cíl zachovává výchozí směr konce paže. Zvolte Jeden krok nebo Spustit a sledujte pohyb k oranžovému
          cíli.`,
      ),
      question(
        'Co se v každém kroku mění?',
        'Cíl zůstává na místě. Regulátor určí zbývající chybu polohy a natočení, přepočítá jakobián a podle ' +
          'něj pootočí rameno, loket i zápěstí.',
      ),
    ],
    `<div>
    ${lab('arm-rrmc')}
    ${question(
      'Jakých rozdílů jste si všimli?',
      'Konec paže se s inverzí i pseudoinverzí pohybuje téměř po přímce. Při transpozici je dráha více ' +
        'zakřivená a konec paže potřebuje k dosažení cíle více kroků.',
    )}
    ${question(
      'V nabídce je také škálovaná transpozice. Co podle vás znamená?',
      `Pro lineární rychlost konce paže dávají inverze i pseudoinverze kloubové rychlosti přímo v
        ${inlineMath('rad/s')}. Po vynásobení transponovaným jakobiánem má výsledek jednotku
        ${inlineMath('m<sup>2</sup>/(rad·s)')}. Abychom dostali ${inlineMath('rad/s')}, musí mít měřítko
        ${inlineMath('<var>α</var>')} jednotku ${inlineMath('(rad/m)<sup>2</sup>')}. V grafu obsahuje vektor
        ${inlineMath('<var class="vector">e</var>')} zbývající chybu polohy a natočení. Pro krok ve směru
        daném transpozicí minimalizuje předpokládanou kvadratickou chybu měřítko`,
      optimalTransposeScale,
    )}
  </div>`,
  ],
  [
    'Řízení síly a statika',
    'Kdy použít transpozici jakobiánu?',
    [
      p(
        `Při držení plakátu u stěny iCub zadává sílu ${tipForce} (N), kterou působí rukou. Rovnost výkonů ji
          převádí na momenty kloubů ${jointTorque} (${inlineMath('N·m')}), i v singulární poloze. Jde o
          momenty pro kontakt; gravitaci zanedbáváme.`,
      ),
      forceToTorque,
      p(
        `Rovnost výkonů platí pro libovolnou myšlenou rychlost kloubů
          ${inlineMath('<var class="vector">q̇</var>')}, při níž je rychlost ruky
          ${inlineMath('<var class="vector">v</var> = <var>J</var><var class="vector">q̇</var>')}, i když je
          paže v klidu.`,
      ),
      question(
        'Jak se transpozice chová při řízení polohy?',
        'Při řízení polohy může být transpozice užitečným přiblížením. Pokud orientace není ' +
          'důležitá, paže s více než třemi stupni volnosti může do stejného bodu v 3D prostoru ' +
          'dosáhnout různě. Výsledek závisí na poloze a zesílení; u singularit může být konvergence ' +
          'pomalá.',
      ),
    ],
    `<div>
    ${photo(
      'assets/holding-poster.jpg',
      'iCub drží plakát u stěny a člověk ho připevňuje páskou.',
      'Stěna působí na ruku opačnou silou. Potřebné momenty v kloubech závisí na poloze paže.',
    )}
  </div>`,
  ],
  [
    'Tlumené nejmenší čtverce',
    'Omezte rychlosti kloubů za cenu větší chyby',
    [
      dampedRates,
      p(
        `Soustavu v závorce řešte jako lineární soustavu. Zesílení je ${inlineMath(
          '<var>σ</var>/(<var>σ</var><sup>2</sup> + <var>λ</var><sup>2</sup>)',
        )}. Tlumení se používá, když má u singularity přednost stabilita před přesným sledováním rychlosti.`,
      ),
      definitions('cs', [
        [
          inlineMath('<var class="vector">q̇</var>, <var class="vector">v</var><sub><var>d</var></sub>'),
          `Úhlové rychlosti kloubů v ${inlineMath('rad/s')} a požadovaná kartézská rychlost úhybu v
            ${inlineMath('m/s')}.`,
        ],
        [
          inlineMath('<var>J</var>, <var>J</var><sup>T</sup>, <var>I</var>'),
          `Jakobián, jeho transpozice a jednotková matice (jedničky na diagonále).
          Exponent ${inlineMath('−1')} značí inverzní ` +
            'matici.',
        ],
        [
          inlineMath('<var>λ</var>, <var>σ</var>'),
          `Tlumení a singulární hodnota matice ${inlineMath('<var>J</var>')}, zde v ${inlineMath('m/rad')}. Posuvník
            ${inlineMath('<var>λ</var>')} určuje penalizaci velkých kloubových rychlostí.`,
        ],
        [
          inlineMath('min, ‖…‖'),
          'Hledáme rychlosti kloubů s nejmenším součtem čtverců délek. První délka měří chybu rychlosti, ' +
            'druhá velikost kloubových rychlostí.',
        ],
      ]),
      question(
        'Jak tato metoda souvisí s pseudoinverzí?',
        `Když se tlumení blíží nule, tlumené řešení se blíží řešení pomocí pseudoinverze. Nastavte ${inlineMath(
          '<var>λ</var> = 0',
        )} a přepínejte mezi oběma metodami. Obě dávají stejné rychlosti kloubů i při úplně natažené paži.`,
      ),
      question(
        'Která metoda se podle vás používá nejčastěji?',
        `Záleží na regulátoru. V blízkosti singularity se často používá metoda tlumených nejmenších čtverců,
          protože při narovnávání paže omezuje nárůst rychlostí kloubů. ${buss}`,
      ),
    ],
    lab('arm-damped'),
  ],
  [
    'RRMC s tlumením',
    'Co se děje na hranici dosahu?',
    [
      p(
        `Oranžový cíl leží ${inlineMath('15 cm')} před koncem paže ve směru osy ${axis(
          'x',
        )} nástroje, přibližně ${inlineMath('2 cm')} za hranicí dosahu paže.`,
      ),
      p(
        `Při ${inlineMath('<var>λ</var> = 0')} zvolte <b>Spustit</b> a sledujte loket při natahování paže.
          Přibližuje se konec paže k cíli, i když loket kmitá sem a tam?`,
      ),
      ask(
        `Zvolte <b>Vrátit paži</b>, nastavte ${inlineMath(
          '<var>λ</var> = 0,10 m/rad',
        )} a pokus zopakujte. Co se děje s celkovou rychlostí kloubů, když chyba polohy přetrvává?`,
      ),
      question(
        'Co zde tlumení zlepší?',
        `V obou případech zůstane chyba polohy asi ${inlineMath(
          '2 cm',
        )}. Bez tlumení úhel lokte v každém kroku přechází přes ${inlineMath(
          '0°',
        )} a mění znaménko. S tlumením se loket ustálí v natažené poloze.`,
      ),
      question(
        'Jak poznáte, kdy pohyb zastavit?',
        'Sledujte konec paže po několik kroků. Pokud se téměř nehýbe nebo kmitá, aniž by se přibližoval k ' +
          'cíli, může řídicí systém pohyb zastavit. Dalším vodítkem je nízká manipulovatelnost při téměř ' +
          'natažené paži. Její konec už lze ve směru natažení posunout jen nepatrně.',
      ),
    ],
    '<div class="lab" data-lab="arm-rrmc" data-damping></div>',
  ],
  [
    'Manipulovatelnost',
    'Kterým směrem se konec paže pohne nejrychleji?',
    [
      p(
        `Zelená <b>elipsa rychlostní manipulovatelnosti</b> ukazuje, jak snadno se může konec paže v této
          poloze pohybovat jednotlivými směry. ${yoshikawa}`,
      ),
      p(
        'Zvolte si směr ze středu elipsy. Čím dál je v tomto směru její okraj, tím rychleji se může konec ' +
          'paže tímto směrem pohybovat.',
      ),
      ask(`Narovnejte loket na ${inlineMath('0°')} a pak otočte ramenem. Který směr pohybu zmizí?`),
      question(
        'Jak to vysvětluje předchozí snímek?',
        'Při plném natažení se elipsa zúží na úsečku kolmou k paži. Konec paže se stále může pohybovat do ' +
          'strany, ale ve směru podél paže je jeho okamžitá rychlost nulová. Proto se zastavil před cílem za ' +
          'hranicí dosahu.',
      ),
    ],
    lab('manipulability'),
  ],
  [
    'Rozhraní pyCub',
    'Získejte jakobián zvoleného článku',
    [
      p(
        'pyCub umí vypočítat jakobián pro zvolený článek. Ve cvičení 4 použijte zasaženou část kůže ' +
          'jako konec jejího kinematického řetězce.',
      ),
      p(
        'Vrácená matice převádí rychlosti kloubů na rychlost článku; sloupce odpovídají pořadí ' +
          'vrácených kloubů. První tři řádky popisují lineární rychlost počátku článku.',
      ),
      ask(
        'Před řešením vyjádřete rychlost úhybu v základní soustavě řetězce. Rychlost počátku článku ' +
          'přibližuje rychlost v místě kontaktu.',
      ),
    ],
    code(
      `skin_part = "r_forearm"
chain = self.get_body_part_from_skin_part(skin_part)

jac, joints = self.client.compute_jacobian(
    chain, end=skin_part
)
linear_jac = jac[:3, :]
# Columns correspond to joints in order`,
      'Příklad v RRMC · Jakobián pravého předloktí',
    ),
  ],
  [
    'Cvičení 4 · Ukázka',
    'Sledujte reakci na kontakt',
    [
      p(
        `Vyberte scénář a přehrajte záznam ze simulátoru rychlostí ${inlineMath('0,625×')}. Každý padající
          míček vytvoří samostatnou úlohu úhybu. K videím se později vraťte a porovnejte je se svými výsledky.`,
      ),
      ask(
        'Porovnejte scénáře <b>Noha a paže</b> a <b>Noha a obě paže</b>. Ověřte úhyb všech ' +
          'zasažených končetin a zvažte, jak regulátor zpracuje souběžné kontakty.',
      ),
      p(
        'Váš regulátor má každou zasaženou část kůže posunout proti normále kontaktu. Sledujte ' +
          'všechny zasažené končetiny, nejen tu, která se pohne první.',
      ),
    ],
    lab('simulator-drop'),
  ],
  [
    'Cvičení 4 · Zadání',
    'Nechte uhnout každou zasaženou končetinu',
    [
      p(
        'Přepněte do <b>Normálního režimu</b> Studia a zvolte <b>Příklady &amp; Cvičení → Course Exercises ' +
          '(1–5) → Exercise 4</b>. Doplňte metodu <code>process()</code> třídy <code>RRMC</code> v souboru ' +
          '<code>exercise_4.py</code> a zachovejte tyto názvy. Použijte objekt předaný do ' +
          '<code>RRMC(client)</code>, nechte zapnutou gravitaci a volání <code>update_simulation()</code> ' +
          'přenechte testeru.',
      ),
      p(
        'Na každé zasažené části kůže použijte jeden kontakt z největšího shluku aktivních taxelů (kožních ' +
          'čidel). Pomocí RRMC zadejte rychlosti kloubů tak, aby každá zasažená část uhnula proti normále ' +
          'dotyku.',
      ),
      p(
        'Klikněte na <b>Spustit tester cvičení</b>. Studio přejde mezi čtyřmi scénáři automaticky. Sledujte, ' +
          'zda uhne každá zasažená končetina.',
      ),
      p(`${exerciseBrief(4, 'cs')} · <a href="${exercise}/exercise_4.py">Šablona</a>`),
    ],
    sequence(['Noha', 'Paže', 'Noha a paže', 'Noha a obě paže'], 'Čtyři scénáře k posouzení pohledem'),
  ],
];

const kids = [
  [
    'Exercise 4',
    'How does a robot <em>feel</em>?',
    [
      p('iCub has lots of tiny sensing spots on its skin. They tell the robot where something has come close.'),
      ask('Play the video. Point to a spot where a ball makes the robot move. Was it on a leg or an arm?'),
    ],
    clipEn,
  ],
  [
    'Artificial skin',
    'Which spots sensed something?',
    [
      p(
        'The coloured dots show skin spots that sense something nearby. The robot can look for a group of ' +
          'neighbouring spots. Each sensing spot is called a <b>taxel</b>.',
      ),
      question(
        'Turn on both groups. Which has more spots?',
        'Group A has six and Group B has three. The robot uses the larger group to decide which way to move.',
      ),
    ],
    lab('skin'),
  ],
  [
    'Skin in the simulator',
    'Where does iCub feel the ball?',
    [
      p('Each dot is one tiny skin sensor. When a sensor detects the ball, its dot turns red.'),
      ask('Select <b>Show contact</b>. Where did the dots turn red? Point to the same spot on your own arm.'),
    ],
    armEn,
  ],
  [
    'Skin in the simulator',
    'Can iCub feel a ball with its leg?',
    [
      p('This time the ball lands on iCub’s raised leg. The red dots show where the leg felt the ball.'),
      ask(
        'Select <b>Show contact</b> and find the red dots. Which part of the leg would you move if the ball ' +
          'landed there?',
      ),
    ],
    legEn,
  ],
  [
    'Why robots use skin',
    'What if the robot can’t see the bump?',
    [
      p(
        'iCub reaches for the cup and bumps the shelf with its forearm. Sensors in its skin can tell where it ' +
          'touched the shelf.',
      ),
      p('A robot can also feel around with its arm to find things in the dark.'),
      ask('Find the red dots. What’s between them and iCub’s eyes?'),
    ],
    shelfEn,
  ],
  [
    'Why robots use skin',
    'How tightly should a robot hold on?',
    [
      p(
        'Sensors on a robot’s fingertips can tell when they touch an object. Some can also tell when it ' +
          'starts slipping out of the robot’s grip.',
      ),
      ask(
        'Imagine holding a ripe strawberry. What could happen if you squeezed too hard? What if you held it ' +
          'too loosely?',
      ),
    ],
    graspEn,
  ],
  [
    'People and robots',
    'Can you guide a robot by touch?',
    [
      p(
        'If a robot is set up to follow your touch, its skin tells it where you are pressing. It can use that ' +
          'signal to move its arm while you work together.',
      ),
      p(
        `You can play games with a robot, too. In a card game, iCub can move its arm out of the way when the
          other player reaches across the table.`,
      ),
      ask('Imagine the robot is helping you hang a poster. How could you show it where to put its hand?'),
    ],
    posterEn,
  ],
  [
    'Partner activity',
    'Take turns being iCub',
    [
      p(
        'Your skin tells you where you feel a touch. Pretend you’re iCub and use that feeling to decide what to ' +
          'move.',
      ),
      ask('Can you move just the part your partner touched?'),
    ],
    sequence(
      [
        'One of you plays iCub. The other gently taps iCub’s hand, elbow, or knee.',
        'When you feel the tap, move that part away from your partner’s hand.',
        'Switch roles and try a different spot.',
      ],
      'Play with a partner',
    ),
  ],
  [
    'React to several balls',
    'Can two limbs dodge at once?',
    [
      p(
        'Choose an example to place the balls. Select <b>Drop balls</b> and watch where iCub moves when the ' +
          'balls touch it.',
      ),
      ask(
        'Try <b>Leg and arm</b>. Before you drop the balls, point to the parts you think will move. Will both ' +
          'move at once?',
      ),
    ],
    lab('ball-drop'),
  ],
  [
    'Exercise 4',
    'Can two limbs dodge at once?',
    [
      p(
        'Choose an example to see where the balls start. Select <b>Drop balls</b> to play the simulator ' +
          'recording.',
      ),
      ask(
        'Try <b>Leg and arm</b>. Before you play the clip, point to the parts you think will move. Which one ' +
          'moves first?',
      ),
    ],
    lab('simulator-drop'),
  ],
];

const kidsCs = [
  [
    'Cvičení 4',
    'Jak robot <em>cítí</em>?',
    [
      p('iCub má na kůži spoustu malých čidel. Ta robotovi prozradí, kde se k němu něco přiblížilo.'),
      ask('Pusť video. Ukaž na místo, kde míček přiměje robota uhnout. Bylo na noze, nebo na ruce?'),
    ],
    clipCs,
  ],
  [
    'Umělá kůže',
    'Která čidla něco zaznamenala?',
    [
      p(
        'Každému malému čidlu na robotově kůži se říká <b>taxel</b>. Každé čidlo má na obrázku svou tečku. ' +
          'Když čidlo zaznamená míček, jeho tečka se zbarví.',
      ),
      question(
        'Zapni obě skupiny. Která má víc barevných teček?',
        'Skupina A má šest barevných teček a skupina B tři. Podle větší skupiny robot pozná, kam má uhnout.',
      ),
    ],
    lab('skin'),
  ],
  [
    'Kůže v simulátoru',
    'Kde iCub ucítí míček?',
    [
      p('Každá tečka je jedno malé čidlo. Když čidlo zaznamená míček, jeho tečka zčervená.'),
      ask('Klikni na <b>Ukázat dotyk</b>. Kde tečky zčervenaly? Ukaž stejné místo na své ruce.'),
    ],
    armCs,
  ],
  [
    'Kůže v simulátoru',
    'Ucítí iCub míček i na noze?',
    [
      p('Tentokrát míček dopadl na zvednutou nohu. Červené tečky ukazují, kde ho iCub ucítil.'),
      ask(
        'Klikni na <b>Ukázat dotyk</b> a najdi červené tečky. Kterou částí nohy bys uhnul, kdyby tam míček ' +
          'dopadl tobě?',
      ),
    ],
    legCs,
  ],
  [
    'Proč robot potřebuje kůži',
    'Co když robot nevidí, do čeho narazil?',
    [
      p('iCub sahá po hrnku a předloktím narazí do police. Čidla v kůži mu prozradí, kde se police dotkl.'),
      p('Robot může rukou hledat věci i potmě, jen podle hmatu.'),
      ask('Najdi červené tečky. Co je mezi nimi a iCubovýma očima?'),
    ],
    shelfCs,
  ],
  [
    'Proč robot potřebuje kůži',
    'Jak pevně má robot držet?',
    [
      p(
        'Čidla na konečcích prstů robotovi řeknou, kdy se dotkl předmětu. Některá poznají i to, že mu předmět ' +
          'začíná klouzat z ruky.',
      ),
      ask(
        'Představ si, že držíš zralou jahodu. Co se stane, když ji stiskneš moc silně? A co když ji budeš ' +
          'držet příliš volně?',
      ),
    ],
    graspCs,
  ],
  [
    'Lidé a roboti',
    'Dá se robot vést dotykem?',
    [
      p(
        'Robot se dá nastavit tak, aby se nechal vést dotykem. Čidla v kůži mu prozradí, kde na něj tlačíš. ' +
          'Podle toho může pohnout rukou a pomoct ti s úkolem.',
      ),
      p(`S robotem si můžeš i zahrát. Když spoluhráč při hře sáhne přes stůl, iCub umí rukou uhnout.`),
      ask('Představ si, že ti robot pomáhá pověsit plakát. Jak mu ukážeš, kam má položit ruku?'),
    ],
    posterCs,
  ],
  [
    'Hra ve dvojici',
    'Zahrajte si na iCuba',
    [
      p('Díky kůži poznáš, kde se tě někdo dotkl. Zkus podle doteku poznat, čím máš uhnout, jako to dělá iCub.'),
      ask('Dokážeš uhnout jen tou částí těla, které se spoluhráč dotkl?'),
    ],
    sequence(
      [
        'Jeden z vás hraje iCuba. Druhý se ho lehce dotkne na ruce, na lokti nebo na koleni.',
        'Jakmile ucítíš dotek, uhni touto částí těla od spoluhráčovy ruky.',
        'Vyměňte si role a zkuste se dotknout jiného místa.',
      ],
      'Jak se hraje',
    ),
  ],
  [
    'Reakce na více míčků',
    'Můžou uhnout dvě končetiny najednou?',
    [
      p(
        'Vyber si pokus. Tlačítkem <b>Pustit míčky</b> je nech spadnout a sleduj, jak iCub uhne, když se ho ' +
          'dotknou.',
      ),
      ask('Podívej se, kde je míček, než začne padat. Která končetina podle tebe uhne a kterým směrem?'),
    ],
    lab('ball-drop'),
  ],
  [
    'Cvičení 4',
    'Můžou uhnout dvě končetiny najednou?',
    [
      p(
        'Vyber si pokus a podívej se, kde jsou míčky na začátku. Tlačítkem <b>Pustit míčky</b> spustíš záznam ' +
          'ze simulátoru.',
      ),
      ask('Podívej se, kde je míček, než začne padat. Která končetina podle tebe uhne a kterým směrem?'),
    ],
    lab('simulator-drop'),
  ],
];

buildDeck(import.meta.url, {
  number: 4,
  title: { en: 'Reactive Control and Robotic Skins', cs: 'Reaktivní řízení a robotická kůže' },
  stylesheet: 'reactive.css',
  en: { university, kids: kids },
  cs: { university: universityCs, kids: kidsCs },
});
