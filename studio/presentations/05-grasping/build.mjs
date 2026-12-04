import {
  buildDeck,
  definitions,
  equation as eq,
  exerciseBrief,
  externalLink,
  inlineMath,
  question,
  steps as sequence,
} from '../build-deck.mjs';

const shared = '../01-push-the-ball';
const exercise = '../../../exercises/exercise_5';
const p = (text) => `<p>${text}</p>`;
const ask = (text) => `<aside>${text}</aside>`;
const lab = (name) => `<div class="lab" data-lab="${name}"></div>`;
const photo = (path, alt, caption) => `<figure class="photo">
  <img src="${path}" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
const momentExamples = (lang) => {
  const cs = lang === 'cs';
  const examples = [
    [
      cs
        ? 'Radiální tlak prochází středem: moment je nulový.'
        : 'A radial push passes through the centre: its moment is zero.',
      '<path d="M52 48 H80" marker-end="url(#force-0)"/>',
    ],
    [
      cs
        ? 'Síla vzhůru na boku vytváří moment po směru hodinových ručiček.'
        : 'An upward force at the side creates a clockwise moment.',
      `<path d="M52 48 V10" marker-end="url(#force-1)"/>
       <path class="moment-arrow" d="M76 17 Q99 13 107 34" marker-end="url(#moment-1)"/>`,
    ],
    [
      cs
        ? 'Stejné síly vzhůru nesou tíhu a jejich momenty se vyruší.'
        : 'Equal upward forces support the weight and their moments cancel.',
      `<path d="M52 48 V10" marker-end="url(#force-2)"/>
       <path d="M108 48 V10" marker-end="url(#force-2)"/>
       <path class="weight-arrow" d="M80 48 V84" marker-end="url(#weight-2)"/>`,
    ],
  ];
  const arrowhead = (id, color) => `<marker id="${id}" viewBox="0 0 10 10" refX="8" refY="5"
    markerWidth="6" markerHeight="6" orient="auto-start-reverse">
    <path d="M0 0 L10 5 L0 10 Z" fill="${color}"/>
  </marker>`;
  const caption = cs
    ? 'Modrá: kontaktní síla · Oranžová: moment · Tmavá: tíha'
    : 'Blue: contact force · Orange: moment · Dark: weight';
  return `<figure class="photo moment-examples"><ol>${examples
    .map(
      ([description, arrows], i) => `
    <li><svg viewBox="0 0 160 96" aria-hidden="true">
      <defs>
        ${arrowhead(`force-${i}`, '#0065bd')}
        ${arrowhead(`moment-${i}`, '#a6520a')}
        ${arrowhead(`weight-${i}`, '#182c40')}
      </defs>
      <circle cx="80" cy="48" r="28" fill="#c7e4c4" stroke="#15796c"/>
      <circle cx="80" cy="48" r="2.5" fill="#182c40"/>
      <g fill="none" stroke="#0065bd" stroke-width="3" stroke-linecap="round">${arrows}</g>
    </svg><span>${description}</span></li>`,
    )
    .join('')}</ol>
    <figcaption>${caption}</figcaption></figure>`;
};
const clip = (label, caption) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-5.jpg" aria-label="${label}">
    <source src="assets/exercise-5.webm" type="video/webm">
    <source src="assets/exercise-5.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;
const clipEn = clip(
  'iCub picks up a green ball from a table',
  'Exercise 5 simulator · The main view shows the right hand lifting the green ball. The small window shows ' +
    'what the left eye sees. Playback is at twice the simulation speed.',
);
const clipCs = clip(
  'iCub zvedá zelený míček ze stolu',
  'Simulátor cvičení 5 · V hlavním záběru zvedá pravá ruka zelený míček. Malé okno ukazuje, co vidí levé oko. ' +
    'Záznam se přehrává dvojnásobnou rychlostí.',
);
const eyeEn = photo(
  '../03-gaze-control/assets/eye-view-green.png',
  'Green ball on a tabletop in an illustrative eye-camera image',
  'Eye-camera illustration · Green ball on the table',
);
const eyeCs = photo(
  '../03-gaze-control/assets/eye-view-green.png',
  'Zelený míček na desce stolu v ilustračním obrazu kamery oka',
  'Ilustrační obraz kamery · Zelený míček na stole',
);
const ferrari = externalLink('Ferrari &amp; Canny [1992]', 'https://doi.org/10.1109/ROBOT.1992.219918');
const ciocarlie = externalLink('Ciocarlie &amp; Allen [2009]', 'https://doi.org/10.1177/0278364909105606');
const eigengraspStudy = externalLink(
  'Ciocarlie et al. [2007]',
  'https://bdml.stanford.edu/twiki/pub/Seabed/LiteratureReview/' +
    'Ciocarlie_Goldfeder_Allen_-_2007_-_Dexterous_Grasping_via_Eigengrasps_A_Low-dimensional_Approach_' +
    'to_a_High-complexity_Problem.pdf',
);
const closure = externalLink(
  'Modern Robotics §12.2.3 [2017]',
  'https://modernrobotics.northwestern.edu/nu-gm-book-resource/12-2-3-force-closure/',
);
const formClosure = externalLink(
  'Modern Robotics §12.1.7 [2017]',
  'https://modernrobotics.northwestern.edu/nu-gm-book-resource/12-1-7-form-closure/',
);
const graspVolume = externalLink(
  'Miller &amp; Allen [2004]',
  'https://www.cs.columbia.edu/~allen/PAPERS/graspit.final.pdf#page=8',
);
const dexNet = externalLink('Dex-Net 2.0 [2017]', 'https://arxiv.org/abs/1703.09312');
const contactGraspNet = externalLink('Contact-GraspNet [2021]', 'https://arxiv.org/abs/2103.14127');
const graspIt = externalLink('GraspIt! [2004]', 'https://www.cs.columbia.edu/~allen/PAPERS/graspit.final.pdf');
const gpd = externalLink('GPD [2017]', 'https://journals.sagepub.com/doi/full/10.1177/0278364917735594');
const tactileGrasp = externalLink('ShapeGrasp [2026]', 'https://arxiv.org/abs/2605.02347');
const rtx = externalLink('RT-2-X [2023]', 'https://arxiv.org/abs/2310.08864');
const piModel = externalLink('π₀.₅ [2025]', 'https://arxiv.org/abs/2504.16054');
const backProjection = eq(`
  <mi>X</mi><mo>=</mo><mfrac>
    <mrow><mo>(</mo><mi>u</mi><mo>−</mo><msub><mi>c</mi><mi>x</mi></msub><mo>)</mo><mi>Z</mi></mrow>
    <msub><mi>f</mi><mi>x</mi></msub>
  </mfrac><mo>,</mo><mspace width=".6em"/>
  <mi>Y</mi><mo>=</mo><mfrac>
    <mrow><mo>(</mo><mi>v</mi><mo>−</mo><msub><mi>c</mi><mi>y</mi></msub><mo>)</mo><mi>Z</mi></mrow>
    <msub><mi>f</mi><mi>y</mi></msub>
  </mfrac>`);

const normalForce = `<msub><mi>f</mi><mi>n</mi></msub>`;
const frictionCone = eq(
  `<mo>‖</mo><msub><mi class="vector" mathvariant="normal">f</mi><mi>t</mi></msub><mo>‖</mo>
<mo>≤</mo><mi>μ</mi>${normalForce}<mo>,</mo>
<mspace width=".5em"/>${normalForce}<mo>≥</mo><mn>0</mn>`,
  `<mi>θ</mi><mo>=</mo><mi>arctan</mi><mspace width=".16em"/><mi>μ</mi>`,
);
const liftForce = eq(`<mn>2</mn><mi>μ</mi>${normalForce}<mo>≥</mo><mi>m</mi><mi>g</mi>`);
const contactMoment = inlineMath(
  '<var class="vector">r</var><sub><var>i</var></sub> × <var class="vector">f</var><sub><var>i</var></sub>',
);
const contactForce = `<msub><mi class="vector" mathvariant="normal">f</mi><mi>i</mi></msub>`;
const wrench = eq(`<msub><mi class="vector" mathvariant="normal">w</mi><mi>i</mi></msub><mo>=</mo>
<mo>(</mo>${contactForce}<mo>,</mo><msub><mi class="vector" mathvariant="normal">r</mi><mi>i</mi></msub>
<mo>×</mo>${contactForce}<mo>)</mo>`);
const totalWrench = eq(`<mi class="vector" mathvariant="normal">w</mi><mo>=</mo>
<munderover><mo>∑</mo><mrow><mi>i</mi><mo>=</mo><mn>1</mn></mrow><mi>N</mi></munderover>
<msub><mi class="vector" mathvariant="normal">w</mi><mi>i</mi></msub><mo>=</mo>
<mo>(</mo><munderover><mo>∑</mo><mrow><mi>i</mi><mo>=</mo><mn>1</mn></mrow><mi>N</mi>
  </munderover>${contactForce}<mo>,</mo>
<munderover><mo>∑</mo><mrow><mi>i</mi><mo>=</mo><mn>1</mn></mrow><mi>N</mi></munderover>
<msub><mi class="vector" mathvariant="normal">r</mi><mi>i</mi></msub><mo>×</mo>${contactForce}<mo>)</mo>`);

const university = [
  [
    'Exercise 5',
    'Grasp the <em>ball</em>',
    [
      p(
        'iCub must find a green ball using its eye camera, bring the right hand around it, then lift it clear ' +
          'of the table. The grasp has to keep holding once the table stops supporting the ball.',
      ),
      ask('In the clip, identify the pregrasp, finger closure and lift. When does the ball leave the table?'),
    ],
    clipEn,
  ],
  [
    'Coulomb friction',
    'Forces that keep a contact from slipping',
    [
      p(
        `The normal force ${inlineMath('<var>f</var><sub><var>n</var></sub>')} pushes the object away from the
          surface. The tangential force ${inlineMath('<var class="vector">f</var><sub><var>t</var></sub>')}
          acts along it. The <b>friction cone</b> is the set of contact forces the surface can exert without
          slipping. Its axis is the normal direction, and its half-angle ${inlineMath('<var>θ</var>')} runs
          from that axis to the cone’s edge. The static friction coefficient ${inlineMath('<var>μ</var>')}
          determines this angle. A required contact force outside the cone cannot be supported without slip.`,
      ),
      frictionCone,
      question(
        'Where does the friction equation come from?',
        `The Coulomb friction model starts with an experimentally motivated rule: the maximum static friction
          magnitude is ${inlineMath('<var>μ</var>')} times the normal force,
          ${inlineMath('<var>μ</var><var>f</var><sub><var>n</var></sub>')}. Static friction adjusts to the
          force needed to prevent sliding, up to that maximum.`,
      ),
      definitions('en', [
        [
          inlineMath('<var>f</var><sub><var>n</var></sub>, <var class="vector">f</var><sub><var>t</var></sub>'),
          `Inward force magnitude and tangential force vector at the contact, in newtons. The bars
            ${inlineMath('‖…‖')} take the vector’s length.`,
        ],
        [
          inlineMath('<var>μ</var>, <var>θ</var>'),
          `Unitless static friction coefficient and the angle from the normal to the cone’s edge. Arctan gives
            the angle whose tangent equals ${inlineMath('<var>μ</var>')}.`,
        ],
        [
          'Friction cone',
          'Set of contact forces the surface can exert without slipping. Greater normal force allows ' +
            'more force along ' +
            'the surface.',
        ],
      ]),
      question(
        'What does each slider change?',
        'Try changing each slider:',
        `<ul>
          <li><b>Friction ${inlineMath('<var>μ</var>')}:</b> Increasing it widens the cone and
            raises the maximum available friction.</li>
          <li><b>Mass:</b> Increasing it raises both the normal force and required friction. In this
            model, it does not change whether the block slips.</li>
          <li><b>Angle:</b> Increasing it reduces the normal force and increases the required
            friction, until the block slips.</li>
        </ul>`,
        p(
          'The arrows show the forces needed to keep the block still. The material in brackets is an ' +
            'approximate example against wood; surface conditions matter.',
        ),
      ),
    ],
    lab('contact'),
  ],
  [
    'Lift against gravity',
    'Squeeze gives friction room to act',
    [
      liftForce,
      p(
        `In this static example, two opposite point contacts at the same height share the weight equally. Each
          needs an upward tangential force of ${inlineMath('<var>m</var><var>g</var>/2')}. Their horizontal
          pushes cancel.`,
      ),
      p('Increasing the squeeze enlarges the available tangential force at that contact.'),
      definitions('en', [
        [
          inlineMath('<var>f</var><sub><var>n</var></sub>, <var>μ</var>'),
          `Squeeze force per finger in newtons, and the static friction coefficient. Each finger can supply up
            to ${inlineMath('<var>μ</var><var>f</var><sub><var>n</var></sub>')} of tangential force.`,
        ],
        [
          inlineMath('<var>m</var>, <var>g</var>, <var>m</var><var>g</var>'),
          `Mass in kilograms, gravitational acceleration (about ${inlineMath('9.81 m/s<sup>2</sup>')}), and
            weight in newtons.`,
        ],
      ]),
      question(
        `Set ${inlineMath('<var>μ</var>')} to ${inlineMath('0.25')}. How much squeeze per finger holds a
          ${inlineMath('0.10 kg')} object?`,
        `About ${inlineMath('1.96 N')} per finger. Each contact supports half the weight, so the minimum
          normal force is ${inlineMath('<var>m</var><var>g</var>/(2<var>μ</var>)')}.`,
      ),
    ],
    lab('friction'),
  ],
  [
    'Contact wrenches',
    'Factor in the moment arm',
    [
      wrench,
      totalWrench,
      p(
        `A <b>wrench</b> combines force (N) and torque (${inlineMath('N·m')}).
          ${inlineMath('<var class="vector">r</var><sub><var>i</var></sub>')} runs from a chosen object origin
          to contact ${inlineMath('<var>i</var>')}. Use the same origin and axes for every wrench before
          adding them. The total contact wrench sums the contributions from all ${inlineMath('<var>N</var>')}
          contacts.`,
      ),
      definitions('en', [
        [
          inlineMath('<var>i</var>, <var class="vector">w</var><sub><var>i</var></sub>'),
          'Contact index and that contact’s combined force-and-torque vector.',
        ],
        [
          inlineMath(
            '<var class="vector">f</var><sub><var>i</var></sub>, <var ' +
              'class="vector">r</var><sub><var>i</var></sub>',
          ),
          `Contact force and offset to the contact from the chosen origin. The cross product
            ${contactMoment}
            gives the torque about that origin.`,
        ],
      ]),
    ],
    momentExamples('en'),
  ],
  [
    'Grasp wrench space (GWS)',
    'Which forces and moments can a grasp produce?',
    [
      p(
        '<b>Grasp wrench space (GWS)</b> is the set of all combined forces and moments that a grasp can produce. ' +
          'Each point represents one possible total wrench from the contacts. Its shape depends on where the ' +
          'contacts are, friction and the forces the fingers can apply.',
      ),
      definitions('en', [
        [
          inlineMath('<var>F</var><sub><var>x</var></sub>, <var>F</var><sub><var>y</var></sub>'),
          `Net horizontal and vertical force, in newtons. In this diagram
            ${inlineMath('<var>F</var><sub><var>x</var></sub>')} is zero and positive
            ${inlineMath('<var>F</var><sub><var>y</var></sub>')} points down.`,
        ],
        [
          inlineMath('<var>τ</var>, <var>R</var>'),
          `Torque in ${inlineMath('N·m')} and the distance from the centre to each contact, set to
            ${inlineMath('<var>R</var> = 1 m')} in this example.`,
        ],
        [
          inlineMath('<var>μ</var>'),
          `Static friction coefficient. Larger ${inlineMath('<var>μ</var>')} allows more sideways force at
            each contact for the same squeeze.`,
        ],
        [
          'Convex hull',
          'Smallest convex region containing the listed points, including the zero-force case. It represents ' +
            'combinations of the available contact forces.',
        ],
      ]),
      p(
        'The same friction must provide both vertical force and torque, so increasing one leaves ' +
          'less capacity for the other. The full GWS includes all force and torque directions.',
      ),
    ],
    lab('wrench'),
  ],
  [
    'Grasp quality',
    'What disturbances can it resist?',
    [
      question(
        'How do form closure and force closure differ?',
        `<b>Form closure</b> means fixed contacts geometrically prevent the object from moving without relying
          on friction. <b>Force closure</b> means a grasp can resist forces and torques in every direction.
          Two hard point contacts cannot resist twisting around the line joining them. ${closure}`,
      ),
      p(
        `Ferrari–Canny ${inlineMath('<var>ε</var>')} measures the margin against the hardest disturbance to
          resist. The larger the sphere that fits around zero in wrench space, the larger the margin.
          ${ferrari}`,
      ),
      question(
        'What does GWS volume measure?',
        `GWS volume measures the size of the achievable wrench region. A larger volume alone does not
          guarantee a good margin in every direction. ${graspVolume}`,
      ),
      question(
        'How many contact points are needed for form closure in 2D and 3D?',
        `In first-order form closure, fixed contacts immobilize the object without relying on friction. At
          least <b>4 point contacts in 2D</b> or <b>7 in 3D</b> are needed. Their positions and surface
          normals must block motion in every direction; the number alone is not enough. ${formClosure}`,
      ),
      question(
        'How many contact points are needed for force closure in 2D and 3D?',
        `For suitable contacts with friction, force closure is possible with as few as <b>2 points in 2D</b>
          or <b>3 hard point contacts in 3D</b>. Two soft contacts can also suffice in 3D if they can resist
          twisting about their normals. The placement and friction matter; these counts alone do not guarantee
          closure. ${closure}`,
      ),
      definitions('en', [
        [
          inlineMath('<var>F</var><sub><var>x</var></sub>, <var>F</var><sub><var>y</var></sub>'),
          `Net horizontal and vertical force, in newtons. In this diagram
            ${inlineMath('<var>F</var><sub><var>x</var></sub>')} is zero and positive
            ${inlineMath('<var>F</var><sub><var>y</var></sub>')} points down.`,
        ],
        [
          inlineMath('<var>τ</var>, <var>R</var>'),
          `Torque in ${inlineMath('N·m')} and the distance from the centre to each contact.`,
        ],
        [
          inlineMath('<var>μ</var>'),
          `Static friction coefficient. Larger ${inlineMath('<var>μ</var>')} allows more sideways force at
            each contact for the same squeeze.`,
        ],
        [
          `${inlineMath('<var>ε</var>')} in the full GWS`,
          'Radius of the largest sphere centred at zero in the full grasp wrench space. Use the same norm, ' +
            'force budget and torque scale across grasps.',
        ],
      ]),
    ],
    lab('quality'),
  ],
  [
    'Eigengrasps',
    'Coordinate many joints with a few numbers',
    [
      p(
        `The human hand has more than 20 degrees of freedom, but when grasping we often move joints together
          rather than controlling each separately. In robotics, coordinated patterns called <b>eigengrasps</b>
          help simplify grasp planning by combining several joint movements. ${ciocarlie}`,
      ),
      definitions('en', [
        ['PCA', 'Principal component analysis finds common patterns of variation across example hand postures.'],
      ]),
      question(
        'How many degrees of freedom does the human hand have, and how many eigengrasps are often enough?',
        `The human hand has <b>more than 20 degrees of freedom</b>. For many common grasps, <b>two dominant
          eigengrasps</b> can capture much of the variation in hand posture. More may be needed for precise or
          varied manipulation. ${eigengraspStudy}`,
      ),
      question(
        'What is often done in robotics?',
        'Common approaches include:',
        `<ul>
          <li><b>Underactuated hands</b> use fewer motors than joint degrees of freedom.</li>
          <li>Some APIs provide a command such as <code>close_hand()</code> that moves all fingers together.</li>
        </ul>`,
      ),
    ],
    lab('posture'),
  ],
  [
    'Exercise 5 · Overview',
    'From seeing the ball to lifting it',
    [
      p(
        'A grasp combines perception and movement. First the robot finds the ball and estimates its ' +
          'position; then it places the hand, closes the fingers and moves the held ball.',
      ),
      p(
        'Each stage depends on the one before it: an inaccurate position or approach can leave the ' +
          'fingers unable to surround the ball.',
      ),
    ],
    sequence(
      [
        '<b>Detect</b> · Find the ball in the camera image and use depth to estimate its position.',
        '<b>Move</b> · Open the hand and approach the ball.',
        '<b>Grasp</b> · Close the fingers around it.',
        '<b>Move</b> · Lift the ball while maintaining the grip.',
      ],
      'The grasping pipeline',
    ),
  ],
  [
    'Perception · RGB',
    'Detect an object in an image',
    [
      p(
        'An <b>RGB camera</b> measures colour at each pixel. A robot can identify an object using colour, shape ' +
          'or a learned detector, then locate the image region that belongs to it.',
      ),
      question(
        'Is detecting exactly “green” sufficient?',
        'No. Lighting and shadows change the apparent colour, so detection needs a range of shades. ' +
          'Other green objects can also cause false detections.',
      ),
      question(
        'Why is a pixel position not enough to reach an object in most cases?',
        'A pixel gives a direction in the image, but objects at different distances can appear at ' +
          'the same pixel. The robot also needs depth and camera calibration.',
      ),
    ],
    eyeEn,
  ],
  [
    'Perception · Depth',
    'Locate the object in 3D',
    [
      p(
        'A depth measurement gives information about the visible surface along a camera ray. ' +
          'Combined with the pixel location and camera calibration, it can be converted into a 3D ' +
          'point in the camera frame.',
      ),
      backProjection,
      definitions('en', [
        [inlineMath('(<var>u</var>, <var>v</var>)'), 'The undistorted pixel position, in pixels.'],
        [
          inlineMath('<var>Z</var>'),
          `Metric depth along the camera’s optical axis. Other depth formats must first be converted to
            ${inlineMath('<var>Z</var>')}.`,
        ],
        [
          inlineMath('<var>f</var><sub><var>x</var></sub>, <var>f</var><sub><var>y</var></sub>'),
          'Camera focal lengths, in pixels.',
        ],
        [
          inlineMath('(<var>c</var><sub><var>x</var></sub>, <var>c</var><sub><var>y</var></sub>)'),
          'The camera’s principal point, in pixels.',
        ],
        [inlineMath('<var>X</var>, <var>Y</var>'), 'The point’s coordinates in the camera frame.'],
      ]),
      question(
        'In our ball example, is depth at the centre of the detected ball enough for grasping?',
        'Not directly. The depth at the centre of the ball’s image usually locates a visible point ' +
          'on its surface, not its actual 3D centre. The ball’s size and shape can help estimate that ' +
          'centre.',
      ),
      question(
        'If depth is not directly available, how can a robot estimate it?',
        'Common approaches include:',
        `<ul>
          <li><b>Stereo vision:</b> Compare corresponding points from two calibrated cameras.</li>
          <li><b>Multiple views:</b> Use images taken from different positions as a camera moves.</li>
          <li><b>Monocular estimation:</b> Estimate depth from one image, often using a learned
            model; metric scale may require extra information.</li>
          <li><b>Active sensing:</b> Measure range using structured light, a time-of-flight camera or lidar.</li>
        </ul>`,
      ),
    ],
    sequence(
      [
        '<b>Pixel</b> · Identify a viewing ray.',
        '<b>Depth</b> · Locate a visible surface point along that ray.',
        '<b>Transform</b> · Express the point in the robot’s frame.',
        '<b>Estimate</b> · Use the object shape to choose a grasp pose.',
      ],
      'Image → depth → 3D position → grasp pose',
    ),
  ],
  [
    'Grasp execution',
    'Open, approach, close, lift',
    [
      p(
        'A <b>grasp pose</b> specifies the hand’s position and orientation relative to the object. The approach ' +
          'must leave room for the open fingers and avoid the object, table and other obstacles.',
      ),
      p(
        'The robot approaches with an open hand, closes its fingers around the object and moves it while ' +
          'maintaining contact. A suitable grip must prevent slipping without damaging the object.',
      ),
      question(
        'With grippers that do not close strictly in parallel, is clearance before grasping enough?',
        'No. The fingertips can sweep downward as they close and hit the table even if the open ' +
          'gripper fits. Clearance must be checked throughout the closing motion.',
      ),
    ],
    lab('hinged-pickup'),
  ],
  [
    'Beyond the pipeline',
    'Other ways to plan a grasp',
    [
      p(
        'The pipeline we described is an engineered approach: perception, position estimation and ' +
          'motion are designed as explicit stages. Other approaches use data and deep learning to ' +
          'predict or refine grasps.',
      ),
      p(
        'These ideas can be combined: a learned model can suggest a grasp, while geometric planning ' +
          'checks reachability and collisions. Feedback can then help correct the grasp during ' +
          'execution.',
      ),
    ],
    sequence(
      [
        `<b>Simulation-based planning</b> · Test and optimize grasps using simulated hands and objects. ${graspIt}`,
        `<b>Candidate scoring</b> · Sample grasps and use a trained model to score them. GPD samples from a
          point cloud; Dex-Net uses depth images. ${gpd} · ${dexNet}`,
        `<b>Grasp generation</b> · Predict possible gripper poses directly from a scene point cloud.
          ${contactGraspNet}`,
        `<b>Vision and touch</b> · Combine visual and tactile information to refine object shape and replan
          grasps. ${tactileGrasp}`,
        `<b>VLA and world models</b> · VLA policies use vision and language to guide actions; world models can
          predict outcomes to support planning or learning. VLA examples: ${rtx} · ${piModel}`,
      ],
      'Examples of grasping approaches',
    ),
  ],
  [
    'Exercise 5 · Assignment',
    'Find, grasp and lift the green ball',
    [
      p(
        'Switch to Studio’s <b>Normal Mode</b> and open <b>Examples &amp; Exercises → Course Exercises (1–5) ' +
          '→ Exercise 5</b>. Complete both <code>Grasper</code> methods in <code>exercise_5.py</code> and keep ' +
          'their names. Use the supplied client and leave gravity on.',
      ),
      p(
        `<code>Grasper(client, eye)</code> uses <code>l_eye</code> by default and also accepts
          <code>r_eye</code>. The green ball has a ${inlineMath('2.5 cm')} radius. Use the starter helpers to
          read colour and depth, recover the world position and move the fingers.`,
      ),
      p(
        `At return, the ball must still be held, with its bottom at least <b>${inlineMath('5 cm')} vertically
          above the tabletop</b>.`,
      ),
      p(
        `${exerciseBrief(5)} · <a href="${exercise}/exercise_5.py">Starter file</a> · <a
          href="${exercise}/exercise_5_tester.py">Tester source</a>`,
      ),
    ],
    sequence(
      [
        '<code>find_the_ball()</code> takes no arguments and returns the green ball’s centre <code>(u, ' +
          'v)</code> in pixels.',
        '<code>grasp(center)</code> uses depth to locate the ball in 3D, closes the fingers, lifts the ball ' +
          'and returns <code>0</code> on success.',
        'Select <b>Run Exercise Tester</b>. It checks the vertical clearance, force-bearing contact with a ' +
          'hand and the return value <code>0</code>.',
      ],
      'What to implement and check',
    ),
  ],
];

const universityCs = [
  [
    'Cvičení 5',
    'Uchopte <em>míček</em>',
    [
      p(
        'iCub má kamerou najít zelený míček, obemknout ho pravou rukou a zvednout ho ze stolu. Úchop musí ' +
          'míček udržet i poté, co ztratí oporu o stůl.',
      ),
      ask('Najděte ve videu přípravnou polohu ruky, sevření prstů a zvednutí. Kdy míček opustí stůl?'),
    ],
    clipCs,
  ],
  [
    'Coulombovo tření',
    'Kdy kontakt neproklouzne',
    [
      p(
        `Normálová síla ${inlineMath('<var>f</var><sub><var>n</var></sub>')} tlačí předmět od povrchu. Tečná
          síla ${inlineMath('<var class="vector">f</var><sub><var>t</var></sub>')} působí podél povrchu.
          <b>Třecí kužel</b> je množina kontaktních sil, kterými může povrch působit bez prokluzu. Jeho osou
          je směr normály a poloviční úhel ${inlineMath('<var>θ</var>')} měříme od této osy k okraji kužele.
          Součinitel statického tření ${inlineMath('<var>μ</var>')} určuje tento úhel. Požadovanou sílu mimo
          kužel kontakt bez prokluzu neudrží.`,
      ),
      frictionCone,
      question(
        'Odkud se bere rovnice tření?',
        `Coulombův model tření vychází z experimentálně podloženého pravidla: maximální velikost statické
          třecí síly je ${inlineMath('<var>μ</var>')} krát normálová síla, tedy
          ${inlineMath('<var>μ</var><var>f</var><sub><var>n</var></sub>')}. Statické tření se přizpůsobí síle
          potřebné k zabránění prokluzu, nejvýše však do této meze.`,
      ),
      definitions('cs', [
        [
          inlineMath('<var>f</var><sub><var>n</var></sub>, <var class="vector">f</var><sub><var>t</var></sub>'),
          `Velikost síly kolmo dovnitř a vektor tečné síly v kontaktu, v newtonech. Značka
            ${inlineMath('‖…‖')} udává délku vektoru.`,
        ],
        [
          inlineMath('<var>μ</var>, <var>θ</var>'),
          `Bezrozměrný součinitel statického tření a úhel mezi normálou a okrajem kužele. Arkustangens je
            úhel, jehož tangens je ${inlineMath('<var>μ</var>')}.`,
        ],
        [
          'Třecí kužel',
          'Množina kontaktních sil, kterými může povrch působit bez prokluzu. Větší normálová síla ' +
            'dovolí větší sílu podél povrchu.',
        ],
      ]),
      question(
        'Co mění jednotlivé posuvníky?',
        'Zkuste změnit každý posuvník:',
        `<ul>
          <li><b>Tření ${inlineMath('<var>μ</var>')}:</b> Jeho zvýšení rozšíří kužel a zvýší
            maximální dostupnou třecí sílu.</li>
          <li><b>Hmotnost:</b> Její zvýšení zvětší normálovou sílu i potřebné tření. V tomto modelu
            však nezmění, zda kvádr proklouzne.</li>
          <li><b>Sklon:</b> Jeho zvýšení zmenší normálovou sílu a zvýší potřebné tření, až kvádr proklouzne.</li>
        </ul>`,
        p(
          'Šipky ukazují síly potřebné k udržení kvádru v klidu. Materiál v závorce je přibližný ' +
            'příklad pro styk se dřevem; záleží i na stavu povrchů.',
        ),
      ),
    ],
    lab('contact'),
  ],
  [
    'Zvedání proti gravitaci',
    'Silnější sevření umožní větší tření',
    [
      liftForce,
      p(
        `V tomto statickém příkladu nesou dva protilehlé bodové kontakty ve stejné výšce tíhu napůl. Každý
          potřebuje tečnou sílu ${inlineMath('<var>m</var><var>g</var>/2')} směrem vzhůru. Vodorovné tlaky se
          vyruší.`,
      ),
      p('Silnější sevření zvyšuje dostupnou tečnou sílu v kontaktu.'),
      definitions('cs', [
        [
          inlineMath('<var>f</var><sub><var>n</var></sub>, <var>μ</var>'),
          `Síla sevření na jeden prst v newtonech a součinitel statického tření. Každý prst přenese tečnou
            sílu nejvýše ${inlineMath('<var>μ</var><var>f</var><sub><var>n</var></sub>')}.`,
        ],
        [
          inlineMath('<var>m</var>, <var>g</var>, <var>m</var><var>g</var>'),
          `Hmotnost v kilogramech, tíhové zrychlení (asi ${inlineMath('9,81 m/s<sup>2</sup>')}) a tíha v newtonech.`,
        ],
      ]),
      question(
        `Nastavte ${inlineMath('<var>μ</var>')} na ${inlineMath('0,25')}. Jakou silou musí každý prst svírat
          předmět o hmotnosti ${inlineMath('0,10 kg')}?`,
        `Přibližně ${inlineMath('1,96 N')} na prst. Každý kontakt nese polovinu tíhy, takže minimální
          normálová síla je ${inlineMath('<var>m</var><var>g</var>/(2<var>μ</var>)')}.`,
      ),
    ],
    lab('friction'),
  ],
  [
    'Síly a momenty v kontaktu',
    'Započítejte rameno síly',
    [
      wrench,
      totalWrench,
      p(
        `Vektor „<b>wrench</b>“ sdružuje sílu (N) a moment síly (${inlineMath('N·m')}).
          ${inlineMath('<var class="vector">r</var><sub><var>i</var></sub>')} vede od zvoleného počátku
          předmětu ke kontaktu ${inlineMath('<var>i</var>')}. Před sčítáním vyjádřete všechny síly i momenty
          ve společné soustavě. Celkový kontaktní wrench je součtem příspěvků ze všech
          ${inlineMath('<var>N</var>')} kontaktů.`,
      ),
      definitions('cs', [
        [
          inlineMath('<var>i</var>, <var class="vector">w</var><sub><var>i</var></sub>'),
          'Index kontaktu a vektor síly a momentu tohoto kontaktu.',
        ],
        [
          inlineMath(
            '<var class="vector">f</var><sub><var>i</var></sub>, <var ' +
              'class="vector">r</var><sub><var>i</var></sub>',
          ),
          `Síla v kontaktu a vektor od zvoleného počátku ke kontaktu. Vektorový součin
            ${contactMoment}
            udává moment vůči tomuto počátku.`,
        ],
      ]),
    ],
    momentExamples('cs'),
  ],
  [
    'Prostor sil a momentů úchopu (GWS)',
    'Jaké síly a momenty úchop vytvoří?',
    [
      p(
        'Grasp Wrench Space (GWS), česky <b>prostor sil a momentů úchopu</b>, je množina všech výsledných sil ' +
          'a momentů, které úchop dokáže vytvořit. Každý bod představuje jeden možný výsledný wrench ' +
          'kontaktů. Tvar prostoru závisí na poloze kontaktů, tření a silách, kterými prsty mohou působit.',
      ),
      definitions('cs', [
        [
          inlineMath('<var>F</var><sub><var>x</var></sub>, <var>F</var><sub><var>y</var></sub>'),
          `Výsledná vodorovná a svislá síla v newtonech. V diagramu je
            ${inlineMath('<var>F</var><sub><var>x</var></sub>')} nulová a kladná
            ${inlineMath('<var>F</var><sub><var>y</var></sub>')} směřuje dolů.`,
        ],
        [
          inlineMath('<var>τ</var>, <var>R</var>'),
          `Moment síly v ${inlineMath('N·m')} a vzdálenost kontaktu od středu, v tomto příkladu
            ${inlineMath('<var>R</var> = 1 m')}.`,
        ],
        [
          inlineMath('<var>μ</var>'),
          `Součinitel statického tření. Větší ${inlineMath('<var>μ</var>')} umožní při stejném sevření větší
            tečnou sílu v kontaktu.`,
        ],
        [
          'Konvexní obal',
          'Nejmenší konvexní oblast obsahující dané body včetně nuly. Zahrnuje kombinace dostupných sil v ' +
            'kontaktech.',
        ],
      ]),
      p(
        'Stejné tření musí zajistit svislou sílu i moment, takže větší nárok na jedno ponechává méně ' +
          'prostoru pro druhé. Celý GWS zahrnuje všechny směry sil a momentů.',
      ),
    ],
    lab('wrench'),
  ],
  [
    'Kvalita úchopu',
    'Jakému zatížení úchop odolá?',
    [
      question(
        'Jak se liší geometrický a silový uzávěr?',
        `<b>Geometrický uzávěr</b> znamená, že pevné kontakty svým uspořádáním brání pohybu předmětu bez
          pomoci tření. <b>Silový uzávěr</b> znamená, že úchop odolá síle i momentu v každém směru. Dva tvrdé
          bodové kontakty nevyrovnají moment kolem své spojnice. ${closure}`,
      ),
      p(
        `Ferrariho–Cannyho ${inlineMath('<var>ε</var>')} měří rezervu v nejméně odolném směru. Čím větší koule
          se vejde kolem nuly v prostoru sil a momentů, tím větší je rezerva. ${ferrari}`,
      ),
      question(
        'Co vyjadřuje objem GWS?',
        `Objem GWS měří velikost oblasti dosažitelných sil a momentů. Větší objem sám o sobě nezaručuje dobrou
          rezervu ve všech směrech. ${graspVolume}`,
      ),
      question(
        'Kolik kontaktních bodů je potřeba pro geometrický uzávěr ve 2D a 3D?',
        `Při geometrickém uzávěru prvního řádu pevné kontakty znehybní předmět bez pomoci tření. Jsou potřeba
          alespoň <b>4 bodové kontakty ve 2D</b> nebo <b>7 ve 3D</b>. Jejich poloha a normály povrchu musí
          bránit pohybu ve všech směrech; samotný počet nestačí. ${formClosure}`,
      ),
      question(
        'Kolik kontaktních bodů je potřeba pro silový uzávěr ve 2D a 3D?',
        `Při vhodném umístění a tření mohou stačit <b>2 body ve 2D</b> nebo <b>3 tvrdé bodové kontakty ve
          3D</b>. Ve 3D mohou stačit i dva měkké kontakty, pokud odolají kroucení kolem své normály. Samotný
          počet uzávěr nezaručuje; záleží také na poloze kontaktů a tření. ${closure}`,
      ),
      definitions('cs', [
        [
          inlineMath('<var>F</var><sub><var>x</var></sub>, <var>F</var><sub><var>y</var></sub>'),
          `Výsledná vodorovná a svislá síla v newtonech. V diagramu je
            ${inlineMath('<var>F</var><sub><var>x</var></sub>')} nulová a kladná
            ${inlineMath('<var>F</var><sub><var>y</var></sub>')} směřuje dolů.`,
        ],
        [
          inlineMath('<var>τ</var>, <var>R</var>'),
          `Moment síly v ${inlineMath('N·m')} a vzdálenost kontaktu od středu.`,
        ],
        [
          inlineMath('<var>μ</var>'),
          `Součinitel statického tření. Větší ${inlineMath('<var>μ</var>')} umožní při stejném sevření větší
            tečnou sílu v kontaktu.`,
        ],
        [
          `${inlineMath('<var>ε</var>')} v celém GWS`,
          'Poloměr největší koule se středem v nule v celém prostoru sil a momentů úchopu. Pro srovnání ' +
            'použijte stejnou normu, limit sil i měřítko momentu.',
        ],
      ]),
    ],
    lab('quality'),
  ],
  [
    'Eigengraspy',
    'Mnoho kloubů, několik parametrů',
    [
      p(
        `Lidská ruka má více než 20 stupňů volnosti, ale při uchopování často pohybujeme klouby společně,
          nikoli každým zvlášť. V robotice pomáhají koordinované vzory zvané <b>eigengraspy</b> zjednodušit
          plánování úchopu kombinací pohybů několika kloubů. ${ciocarlie}`,
      ),
      definitions('cs', [
        ['PCA', 'Analýza hlavních komponent hledá společné vzory změn mezi vzorovými polohami ruky.'],
      ]),
      question(
        'Kolik stupňů volnosti má lidská ruka a kolik eigengraspů často stačí?',
        `Lidská ruka má <b>více než 20 stupňů volnosti</b>. Pro mnoho běžných úchopů mohou <b>dva dominantní
          eigengraspy</b> zachytit velkou část variability poloh ruky. Přesná nebo rozmanitější manipulace
          jich může vyžadovat více. ${eigengraspStudy}`,
      ),
      question(
        'Jak se to často řeší v robotice?',
        'Časté přístupy zahrnují:',
        `<ul>
          <li><b>Podaktuované ruce</b> používají méně motorů než kloubových stupňů volnosti.</li>
          <li>Některá API poskytují příkaz jako <code>close_hand()</code>, který pohne všemi prsty společně.</li>
        </ul>`,
      ),
    ],
    lab('posture'),
  ],
  [
    'Cvičení 5 · Přehled',
    'Od nalezení míčku k jeho zvednutí',
    [
      p(
        'Úchop spojuje vnímání a pohyb. Robot nejprve najde míček a odhadne jeho polohu; pak nastaví ' +
          'ruku, sevře prsty a uchopený míček přemístí.',
      ),
      p('Každá fáze závisí na té předchozí: nepřesná poloha nebo přiblížení může prstům zabránit míček obemknout.'),
    ],
    sequence(
      [
        '<b>Najděte</b> · Vyhledejte míček v obrazu a pomocí hloubky odhadněte jeho polohu.',
        '<b>Přibližte</b> · Otevřete ruku a přesuňte ji k míčku.',
        '<b>Uchopte</b> · Sevřete kolem míčku prsty.',
        '<b>Přemístěte</b> · Zvedněte míček a přitom jej držte.',
      ],
      'Postup uchopení',
    ),
  ],
  [
    'Vnímání · RGB',
    'Detekce předmětu v obraze',
    [
      p(
        '<b>RGB kamera</b> zaznamenává barvu každého pixelu. Robot může předmět rozpoznat podle barvy, tvaru ' +
          'nebo pomocí naučeného detektoru a určit oblast obrazu, která k němu patří.',
      ),
      question(
        'Stačí detekovat přesně „zelenou“?',
        'Ne. Osvětlení a stíny mění zdánlivou barvu, proto detekce potřebuje rozsah odstínů. Jiné ' +
          'zelené předměty mohou také vést k chybné detekci.',
      ),
      question(
        'Proč ve většině případů nestačí poloha pixelu k dosažení předmětu?',
        'Pixel určuje směr v obraze, ale na stejném pixelu se mohou zobrazit předměty v různých ' +
          'vzdálenostech. Robot potřebuje také hloubku a kalibraci kamery.',
      ),
    ],
    eyeCs,
  ],
  [
    'Vnímání · Hloubka',
    'Určete polohu předmětu v prostoru',
    [
      p(
        'Měření hloubky poskytuje informaci o viditelném povrchu podél paprsku kamery. Spolu s ' +
          'polohou pixelu a kalibrací kamery umožňuje určit 3D bod v soustavě kamery.',
      ),
      backProjection,
      definitions('cs', [
        [inlineMath('(<var>u</var>, <var>v</var>)'), 'Poloha pixelu po odstranění zkreslení, v pixelech.'],
        [
          inlineMath('<var>Z</var>'),
          `Metrická hloubka podél optické osy kamery. Jiné formáty hloubky je nejprve nutné převést na
            ${inlineMath('<var>Z</var>')}.`,
        ],
        [
          inlineMath('<var>f</var><sub><var>x</var></sub>, <var>f</var><sub><var>y</var></sub>'),
          'Ohniskové vzdálenosti kamery v pixelech.',
        ],
        [
          inlineMath('(<var>c</var><sub><var>x</var></sub>, <var>c</var><sub><var>y</var></sub>)'),
          'Hlavní bod kamery v pixelech.',
        ],
        [inlineMath('<var>X</var>, <var>Y</var>'), 'Souřadnice bodu v soustavě kamery.'],
      ]),
      question(
        'Stačí v příkladu s míčkem hloubka ve středu jeho detekovaného obrazu k uchopení?',
        'Ne přímo. Hloubka ve středu obrazu míčku obvykle určuje viditelný bod na jeho povrchu, ' +
          'nikoli jeho skutečný prostorový střed. Velikost a tvar míčku mohou pomoci tento střed ' +
          'odhadnout.',
      ),
      question(
        'Jak může robot odhadnout hloubku, pokud ji nemá přímo k dispozici?',
        'Běžné postupy zahrnují:',
        `<ul>
          <li><b>Stereovidění:</b> Porovnání odpovídajících bodů z dvojice kalibrovaných kamer.</li>
          <li><b>Více pohledů:</b> Využití snímků z různých poloh pohybující se kamery.</li>
          <li><b>Monokulární odhad:</b> Odhad hloubky z jediného obrazu, často pomocí naučeného
            modelu; pro metrické měřítko mohou být potřeba další informace.</li>
          <li><b>Aktivní snímání:</b> Měření vzdálenosti pomocí strukturovaného světla,
            time-of-flight kamery nebo lidaru.</li>
        </ul>`,
      ),
    ],
    sequence(
      [
        '<b>Pixel</b> · Určete paprsek pohledu.',
        '<b>Hloubka</b> · Najděte viditelný bod na povrchu.',
        '<b>Transformace</b> · Vyjádřete bod v soustavě robota.',
        '<b>Odhad</b> · Podle tvaru předmětu zvolte úchopovou polohu.',
      ],
      'Obraz → hloubka → poloha v prostoru → úchopová poloha',
    ),
  ],
  [
    'Provedení úchopu',
    'Otevřete, přibližte, sevřete a zvedněte',
    [
      p(
        '<b>Úchopová poloha</b> určuje pozici a orientaci ruky vůči předmětu. Přiblížení musí ponechat prostor ' +
          'pro otevřené prsty a vyhnout se předmětu, stolu i dalším překážkám.',
      ),
      p(
        'Robot přiblíží otevřenou ruku, sevře prsty kolem předmětu a přemístí jej při zachování kontaktu. ' +
          'Vhodný úchop musí zabránit prokluzu, aniž by předmět poškodil.',
      ),
      question(
        'Stačí u chapadel, která se nezavírají přesně rovnoběžně, zkontrolovat odstup od stolu před uchopením?',
        'Ne. Konečky prstů mohou při zavírání klesnout a narazit do stolu, přestože se otevřené ' +
          'chapadlo vejde. Odstup je nutné kontrolovat během celého pohybu sevření.',
      ),
    ],
    lab('hinged-pickup'),
  ],
  [
    'Za hranice postupu',
    'Další způsoby plánování úchopu',
    [
      p(
        'Popsaný postup je inženýrský přístup: vnímání, odhad polohy a pohyb jsou navržené jako ' +
          'samostatné fáze. Jiné přístupy využívají data a hluboké učení k předpovědi nebo úpravě ' +
          'úchopu.',
      ),
      p(
        'Tyto postupy lze kombinovat: naučený model může navrhnout úchop a geometrické plánování ' +
          'ověřit dosažitelnost a kolize. Zpětná vazba pak může pomoci úchop při provádění opravit.',
      ),
    ],
    sequence(
      [
        `<b>Plánování v simulaci</b> · Testování a optimalizace úchopů pomocí simulovaných rukou a předmětů.
          ${graspIt}`,
        `<b>Hodnocení kandidátů</b> · Model hodnotí navržené úchopy. GPD je vzorkuje z mračna bodů; Dex-Net
          využívá hloubkové obrazy. ${gpd} · ${dexNet}`,
        `<b>Generování úchopů</b> · Model přímo z mračna bodů scény navrhuje možné polohy chapadla.
          ${contactGraspNet}`,
        `<b>Zrak a hmat</b> · Kombinace obrazových a hmatových informací zpřesňuje tvar předmětu a umožňuje
          přeplánovat úchop. ${tactileGrasp}`,
        `<b>VLA a modely světa</b> · VLA strategie využívají obraz a jazyk k řízení akcí; modely světa mohou
          předpovídat výsledky pro plánování nebo učení. Příklady VLA: ${rtx} · ${piModel}`,
      ],
      'Příklady přístupů k uchopování',
    ),
  ],
  [
    'Cvičení 5 · Zadání',
    'Najděte, uchopte a zvedněte zelený míček',
    [
      p(
        'Přepněte do <b>Normálního režimu</b> Studia a zvolte <b>Příklady &amp; Cvičení → Course Exercises ' +
          '(1–5) → Exercise 5</b>. Doplňte obě metody třídy <code>Grasper</code> v souboru ' +
          '<code>exercise_5.py</code> a zachovejte jejich názvy. Použijte předaný objekt <code>client</code> a ' +
          'nechte zapnutou gravitaci.',
      ),
      p(
        `<code>Grasper(client, eye)</code> používá výchozí oko <code>l_eye</code> a přijímá i
          <code>r_eye</code>. Zelený míček má poloměr ${inlineMath('2,5 cm')}. Využijte pomocné metody pro
          čtení barvy a hloubky, výpočet polohy ve světě a pohyb prstů.`,
      ),
      p(
        `Při návratu z metody musí robot stále držet míček a jeho spodní okraj musí být <b>alespoň
          ${inlineMath('5 cm')} svisle nad deskou stolu</b>.`,
      ),
      p(
        `${exerciseBrief(5, 'cs')} · <a href="${exercise}/exercise_5.py">Šablona</a> · <a
          href="${exercise}/exercise_5_tester.py">Zdroj testeru</a>`,
      ),
    ],
    sequence(
      [
        '<code>find_the_ball()</code> je bez argumentů a vrátí střed zeleného míčku <code>(u, v)</code> v ' +
          'pixelech.',
        '<code>grasp(center)</code> určí polohu míčku v prostoru z hloubky, sevře prsty, zvedne míček a při ' +
          'úspěchu vrátí <code>0</code>.',
        'Klikněte na <b>Spustit tester cvičení</b>. Tester ověří svislou vzdálenost, silový kontakt s rukou a ' +
          'návratovou hodnotu <code>0</code>.',
      ],
      'Co doplnit a jak to ověřit',
    ),
  ],
];

const kids = [
  [
    'Exercise 5',
    'How does iCub <em>pick up a ball</em>?',
    [
      p('iCub looks for a green ball, moves its hand around it, and lifts it off the table.'),
      ask('Play the clip. Find the ball in the little camera view. When does it leave the table in the big view?'),
    ],
    clipEn,
  ],
  [
    'Try a grasp',
    'Lift the ball to the dashed line',
    [
      p(
        'Slide the open hand around the ball. Press <b>Close fingers</b> and try lifting. Watch the bottom of ' +
          'the ball.',
      ),
      ask(
        `Can you keep the ball in the hand and lift it ${inlineMath('5 cm')} above the table? What happens if
          you open the fingers up there?`,
      ),
    ],
    lab('pickup'),
  ],
  [
    'Grip',
    'Help the ball stay between two fingers',
    [
      p(
        'When you pick up something slippery, your fingers slide more easily. <b>Friction</b> is the force that ' +
          'resists sliding and helps you hold it up.',
      ),
      question(
        'Turn down the friction until the ball slips. Can a stronger squeeze hold it again?',
        'Try increasing the squeeze. At the same friction, pressing harder helps the fingers hold the ball.',
      ),
    ],
    lab('friction'),
  ],
  [
    'Think like a robot',
    'What if the ball slips?',
    [
      p(
        'If the ball slips, the robot can try again. It can move its hand or change its grip. ' +
          'Remember the artificial skin from the last presentation? Its sensors can help a robot ' +
          'detect contact.',
      ),
      ask('Try holding a soft ball gently. What happens when you loosen your fingers?'),
    ],
    sequence(
      [
        '<b>Look</b> · Did the ball slip?',
        '<b>Adjust</b> · Move your hand or change your grip.',
        '<b>Try again</b> · Lift gently.',
      ],
      'Try again if the ball slips',
    ),
  ],
  [
    'The whole journey',
    'How does the ball get into the air?',
    [
      p('The robot follows a series of steps. Each step helps it get ready for the next one.'),
      ask('Can you act out the steps with your hand?'),
    ],
    sequence(
      [
        '<b>Find</b> · Find the ball on the table.',
        '<b>Reach</b> · Move the open hand down around it.',
        '<b>Grasp</b> · Close the fingers.',
        '<b>Lift</b> · Raise the ball.',
      ],
      'Steps for picking up the ball',
    ),
  ],
  [
    'Robot eyes',
    'Can you spot the ball?',
    [
      p('iCub uses a camera in its eye to look at the table. The green ball stands out against the table.'),
      ask('Point to the ball. Can you find something green near you?'),
    ],
    photo(
      '../03-gaze-control/assets/eye-view-green.png',
      'A green ball on a table seen by iCub’s eye camera',
      'Eye-camera illustration · Green ball on the table',
    ),
  ],
  [
    'Finding the ball',
    'Where should the hand go?',
    [
      p('Finding the ball in the picture helps the robot work out where to reach on the table.'),
      ask(
        'Point to the ball, then pretend to move your hand down around it. What could happen if you reach beside it?',
      ),
    ],
    sequence(
      [
        '<b>Look</b> · Find the ball in the picture.',
        '<b>Reach</b> · Move towards the ball.',
        '<b>Check</b> · Is the hand around it?',
      ],
      'Looking and reaching',
    ),
  ],
  [
    'Robot hand',
    'First open, then close',
    [
      p('The hand needs room to go around the ball. Then the fingers close to hold it.'),
      ask('Pretend to pick up a ball. Can you open your hand, close your fingers and lift it?'),
    ],
    sequence(
      [
        '<b>Open</b> · Make room for the ball.',
        '<b>Close</b> · Hold the ball gently.',
        '<b>Lift</b> · Raise your hand.',
      ],
      'Three steps to pick up a ball',
    ),
  ],
  [
    'Your turn',
    'Can you teach a robot?',
    [
      p('A robot needs clear instructions, one step at a time.'),
      ask('Give a friend the steps to pick up a soft ball. Can they follow your instructions?'),
    ],
    sequence(
      [
        '<b>Find</b> the ball.',
        '<b>Reach</b> with an open hand.',
        '<b>Close</b> your fingers.',
        '<b>Lift</b> and hold.',
      ],
      'Tell a friend the steps',
    ),
  ],
];

const kidsCs = [
  [
    'Cvičení 5',
    'Jak iCub <em>zvedne míček</em>?',
    [
      p('iCub hledá zelený míček, obemkne ho rukou a zvedne ho ze stolu.'),
      ask('Pusť video. Najdi míček v malém okně s kamerou. Kdy ve velkém záběru opustí stůl?'),
    ],
    clipCs,
  ],
  [
    'Vyzkoušej úchop',
    'Zvedni míček k čárkované čáře',
    [
      p(
        'Posuň otevřenou ruku kolem míčku. Stiskni <b>Sevři prsty</b> a zkus ruku zvednout. Sleduj spodní ' +
          'okraj míčku.',
      ),
      ask(
        `Dokážeš míček zvednout ${inlineMath('5 cm')} nad stůl a udržet ho v ruce? Co se stane, když nahoře
          rozevřeš prsty?`,
      ),
    ],
    lab('pickup'),
  ],
  [
    'Držení',
    'Udrž míček mezi dvěma prsty',
    [
      p(
        'Když zvedáš něco kluzkého, prsty po povrchu snadno sklouznou. <b>Tření</b> je síla, která brání klouzání. ' +
          'Proto pomáhá prstům předmět udržet.',
      ),
      question(
        'Zmenši tření, až míček vyklouzne. Pomůže silnější sevření?',
        'Zkus ho sevřít silněji. Při stejném tření pomůže větší tlak prstů míček udržet.',
      ),
    ],
    lab('friction'),
  ],
  [
    'Přemýšlej jako robot',
    'Co když míček klouže?',
    [
      p(
        'Když míček klouže, robot to může zkusit znovu. Může posunout ruku nebo změnit sevření. ' +
          'Pamatuješ na umělou kůži z minulé prezentace? Její čidla mohou robotovi pomoci poznat ' +
          'dotyk.',
      ),
      ask('Zkus jemně podržet měkký míček. Co se stane, když prsty povolíš?'),
    ],
    sequence(
      [
        '<b>Podívej se</b> · Vyklouzl míček?',
        '<b>Uprav úchop</b> · Posuň ruku nebo změň sevření.',
        '<b>Zkus to znovu</b> · Jemně zvedni míček.',
      ],
      'Zkus to znovu, když míček klouže',
    ),
  ],
  [
    'Celý postup',
    'Jak dostat míček do vzduchu?',
    [
      p('Robot postupuje krok za krokem. Každý krok ho připraví na ten další.'),
      ask('Dokážeš jednotlivé kroky předvést rukou?'),
    ],
    sequence(
      [
        '<b>Najdi</b> · Najdi míček na stole.',
        '<b>Přibliž</b> · Spusť otevřenou ruku kolem míčku.',
        '<b>Uchop</b> · Sevři prsty.',
        '<b>Zvedni</b> · Zvedni míček.',
      ],
      'Kroky ke zvednutí míčku',
    ),
  ],
  [
    'Robotovy oči',
    'Najdeš míček?',
    [
      p('iCub se dívá na stůl kamerou v oku. Zelený míček na stole dobře vidí.'),
      ask('Ukaž na míček. Najdeš ve svém okolí něco zeleného?'),
    ],
    photo(
      '../03-gaze-control/assets/eye-view-green.png',
      'Zelený míček na stole v obraze kamery iCuba',
      'Ilustrační obraz kamery · Zelený míček na stole',
    ),
  ],
  [
    'Hledání míčku',
    'Kam má ruka zamířit?',
    [
      p('Když robot najde míček v obrázku, může zjistit, kam má na stole sáhnout.'),
      ask('Ukaž na míček a předveď, jak kolem něj spustíš ruku. Co se stane, když sáhneš vedle?'),
    ],
    sequence(
      [
        '<b>Podívej se</b> · Najdi míček v obrázku.',
        '<b>Přibliž ruku</b> · Zamiř k míčku.',
        '<b>Zkontroluj</b> · Je ruka kolem něj?',
      ],
      'Pohled a přiblížení ruky',
    ),
  ],
  [
    'Robotova ruka',
    'Nejdřív otevři, pak sevři',
    [
      p('Ruka potřebuje místo, aby se dostala kolem míčku. Potom se prsty sevřou a míček podrží.'),
      ask('Představ si, že zvedáš míček. Dokážeš otevřít ruku, sevřít prsty a zvednout ji?'),
    ],
    sequence(
      [
        '<b>Otevři</b> · Udělej místo pro míček.',
        '<b>Sevři</b> · Jemně míček podrž.',
        '<b>Zvedni</b> · Zvedni ruku.',
      ],
      'Tři kroky ke zvednutí míčku',
    ),
  ],
  [
    'Teď ty',
    'Dokážeš naučit robota?',
    [
      p('Robot potřebuje jasné pokyny, jeden krok po druhém.'),
      ask('Řekni kamarádovi, jak zvednout měkký míček. Dokáže se řídit tvými pokyny?'),
    ],
    sequence(
      ['<b>Najdi</b> míček.', '<b>Přibliž</b> otevřenou ruku.', '<b>Sevři</b> prsty.', '<b>Zvedni</b> a drž.'],
      'Řekni kamarádovi jednotlivé kroky',
    ),
  ],
];

buildDeck(import.meta.url, {
  number: 5,
  title: { en: 'Grasping', cs: 'Uchopování' },
  stylesheet: 'grasping.css',
  en: { university, kids },
  cs: { university: universityCs, kids: kidsCs },
});
