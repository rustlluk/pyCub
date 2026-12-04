// Regenerate the offline HTML decks with "node studio/presentations/01-push-the-ball/build.mjs".
import {
  axis,
  buildDeck,
  definitions,
  equation,
  exerciseBrief,
  inlineMath,
  pythonBlock,
  question,
  steps,
} from '../build-deck.mjs';
import { kidControls, studentControls } from './control-slides.mjs';
import { kidProgramming } from './kid-programming.mjs';

const photo = (file, alt, caption) => `<figure class="photo">
  <img src="assets/${file}.png" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
function controlPhoto(file, alt, caption) {
  const path = 'assets/' + file + '.png';
  const zoom = file.endsWith('-cs') ? 'Zvětšit snímek' : 'Enlarge image';
  return `<figure class="photo">
  <img src="${path}" alt="${alt}">
  <figcaption>${caption} · <a href="${path}" target="_blank" rel="noopener">${zoom}</a></figcaption>
</figure>`;
}
const scene = photo(
  'robot',
  'Blue and white iCub facing a red ball on a table',
  'pyCub simulator · Red ball on the table in front of iCub',
);
const table = photo(
  'table',
  'Side view of the simulated robot with bent elbows and a ball on the table',
  'pyCub simulator · Side view of the bent arm',
);
const studio = photo(
  'studio',
  'Studio launcher showing Kid GUI (Buttons) at upper left and Normal Mode at lower left',
  'pyCub Studio · Mode selection',
);
const reachCode = pythonBlock(`start = client.end_effector.get_position()
goal = start.pos.copy()
goal[2] += 0.02
client.move_cartesian(Pose(goal, start.ori))
end = client.end_effector.get_position()
print(goal[2] - end.pos[2])`);
const lab = (type) => `<div class="lab" data-lab="${type}"></div>`;
const prompt = (title, text) => `<aside><b>${title}</b> ${text}</aside>`;
const derivation = (label, paragraphs, formula = '') => `<details class="derivation question">
  <summary>${label}</summary>${formula ? `\n  ${formula}` : ''}
${paragraphs.map((text) => `  <p>${text}</p>`).join('\n')}
</details>`;
const movementSolution = (label, moves, caption) => `<details class="question">
  <summary>${label}</summary>
  ${steps(moves, caption)}
</details>`;
const forwardKinematics = equation(
  `<mi>x</mi><mo>=</mo><msub><mi>L</mi><mn>1</mn></msub><mi>cos</mi><msub><mi>q</mi><mn>1</mn></msub><mo>+</mo>
<msub><mi>L</mi><mn>2</mn></msub><mi>cos</mi><mo>(</mo><msub><mi>q</mi><mn>1</mn></msub><mo>+</mo>
  <msub><mi>q</mi><mn>2</mn></msub><mo>)</mo>`,
  `<mi>y</mi><mo>=</mo><msub><mi>L</mi><mn>1</mn></msub><mi>sin</mi><msub><mi>q</mi><mn>1</mn></msub><mo>+</mo>
<msub><mi>L</mi><mn>2</mn></msub><mi>sin</mi><mo>(</mo><msub><mi>q</mi><mn>1</mn></msub><mo>+</mo>
  <msub><mi>q</mi><mn>2</mn></msub><mo>)</mo>`,
);
const cosineRule = inlineMath('<var>x</var><sup>2</sup> + <var>y</var><sup>2</sup> = ' +
  '<math><msubsup><mi>L</mi><mn>1</mn><mn>2</mn></msubsup></math> + ' +
  '<math><msubsup><mi>L</mi><mn>2</mn><mn>2</mn></msubsup></math> + 2 <var>L</var><sub>1</sub> ' +
  '<var>L</var><sub>2</sub> cos <var>q</var><sub>2</sub>');
const inverseKinematics = equation(
  `<mi>c</mi><mo>=</mo><mfrac>
  <mrow><msup><mi>x</mi><mn>2</mn></msup><mo>+</mo><msup><mi>y</mi><mn>2</mn></msup><mo>−</mo>
    <msubsup><mi>L</mi><mn>1</mn><mn>2</mn></msubsup><mo>−</mo><msubsup><mi>L</mi><mn>2</mn><mn>2</mn></msubsup></mrow>
  <mrow><mn>2</mn><msub><mi>L</mi><mn>1</mn></msub><msub><mi>L</mi><mn>2</mn></msub></mrow>
</mfrac>`,
  `<msub><mi>q</mi><mn>2</mn></msub><mo>=</mo><mo>±</mo><mi>arccos</mi><mo>(</mo><mi>c</mi><mo>)</mo>`,
  `<msub><mi>q</mi><mn>1</mn></msub><mo>=</mo><mi>α</mi><mo>−</mo><mi>β</mi>`,
  `<mi>α</mi><mo>=</mo><mi>atan2</mi><mo>(</mo><mi>y</mi><mo>,</mo><mi>x</mi><mo>)</mo>`,
  `<mi>β</mi><mo>=</mo><mi>atan2</mi><mo>(</mo><msub><mi>y</mi><mn>0</mn></msub><mo>,</mo>
<msub><mi>x</mi><mn>0</mn></msub><mo>)</mo>`,
  `<msub><mi>x</mi><mn>0</mn></msub><mo>=</mo><msub><mi>L</mi><mn>1</mn></msub><mo>+</mo>
<msub><mi>L</mi><mn>2</mn></msub><mi>cos</mi><msub><mi>q</mi><mn>2</mn></msub><mo>,</mo>
<mspace width=".5em"/><msub><mi>y</mi><mn>0</mn></msub><mo>=</mo><msub><mi>L</mi><mn>2</mn></msub>
<mi>sin</mi><msub><mi>q</mi><mn>2</mn></msub>`,
);
const workspace =
  equation(`<mo>|</mo><msub><mi>L</mi><mn>1</mn></msub><mo>−</mo><msub><mi>L</mi><mn>2</mn></msub><mo>|</mo>
<mo>≤</mo><mi>r</mi><mo>≤</mo><msub><mi>L</mi><mn>1</mn></msub><mo>+</mo><msub><mi>L</mi><mn>2</mn></msub>`);
const referenceAngle = (start, goal) =>
  equation(
    `<msub><mi>q</mi><mi>r</mi></msub><mo>(</mo><mi>t</mi><mo>)</mo><mo>=</mo>
<mo>(</mo><mn>1</mn><mo>−</mo><mi>s</mi><mo>(</mo><mi>t</mi><mo>)</mo><mo>)</mo><msub><mi>q</mi>
  <mtext>${start}</mtext></msub>
<mo>+</mo><mi>s</mi><mo>(</mo><mi>t</mi><mo>)</mo><msub><mi>q</mi><mtext>${goal}</mtext></msub>`,
    `<mn>0</mn><mo>≤</mo><mi>s</mi><mo>(</mo><mi>t</mi><mo>)</mo><mo>≤</mo><mn>1</mn>`,
  );
const feedback = equation(
  `<mi>e</mi><mo>=</mo><msub><mi>q</mi><mi>r</mi></msub><mo>−</mo><mi>q</mi>`,
  `<mi>v</mi><mo>=</mo><msub><mi>K</mi><mi>p</mi></msub><mi>e</mi>`,
);

const university = [
  [
    'Robot control',
    'How does a robot <em>reach?</em>',
    [
      '<p>To push the ball, iCub has to bring its hand to the right spot and move it in the right direction. ' +
        'The robot controls joints, so how does it turn a goal for the hand into a motion?</p>',
      '<p class="route">Forward kinematics · Inverse kinematics · Feedback</p>',
      definitions('en', [
        ['Forward kinematics', 'Given the joint angles, find where the hand is.'],
        ['Inverse kinematics (IK)', 'Given the desired hand pose, find joint angles that reach it.'],
        ['Feedback', 'Measure what the robot did and use that measurement to correct the next command.'],
      ]),
    ],
    scene,
  ],
  [
    'The model',
    'How do you describe the same pose?',
    [
      `<p>In <b>joint space</b>, a pose is a list of joint angles. In our tabletop model, ${inlineMath(
        '<var>q</var><sub>1</sub>',
      )} measures the upper arm from the horizontal axis, and ${inlineMath(
        '<var>q</var><sub>2</sub>',
      )} measures the forearm relative to the upper arm.</p>`,
      `<p>In <b>task space</b>, describe where the hand is with ${axis('x')} and ${axis(
        'y',
      )} coordinates measured from the shoulder. A full 3D hand pose also includes orientation.</p>`,
      definitions('en', [
        [
          'Joint space',
          'All poses described by the joints. One point in this space specifies one angle for each movable ' +
            'joint.',
        ],
        [
          'Task space',
          'Describe the pose of the part doing the work, here the hand. The diagram uses x for horizontal ' +
            'distance and y for vertical distance from the shoulder.',
        ],
      ]),
      question(
        'Which links rotate if you move only the shoulder?',
        'Both. The upper arm carries the elbow and forearm with it. Move the shoulder slider while keeping ' +
          'the elbow setting fixed.',
      ),
    ],
    lab('fk'),
  ],
  [
    'Forward kinematics',
    'Where will the hand land?',
    [
      `<p>Each link adds a displacement. The forearm points at ${inlineMath(
        '<var>q</var><sub>1</sub> + <var>q</var><sub>2</sub>',
      )} because its hinge moves with the upper arm.</p>`,
      forwardKinematics,
      definitions('en', [
        [
          inlineMath('<var>x</var>, <var>y</var>'),
          'Horizontal and vertical coordinates of the hand, in centimetres from the shoulder.',
        ],
        [
          inlineMath('<var>q</var><sub>1</sub>, <var>q</var><sub>2</sub>'),
          'Shoulder angle from the horizontal and forearm angle relative to the upper arm, respectively.',
        ],
        [
          inlineMath('<var>L</var><sub>1</sub>, <var>L</var><sub>2</sub>'),
          `Lengths of the upper arm and forearm. Each is ${inlineMath('10 cm')} here.`,
        ],
        [
          inlineMath('cos, sin'),
          'Cosine gives the horizontal fraction of a link’s length and sine the vertical fraction, for an ' +
            `angle measured from the ${axis('x')}-axis.`,
        ],
      ]),
      question(
        `Both links are ${inlineMath('10 cm')} long. Where does the hand land at ${inlineMath('(0°, 90°)')}?`,
        `The first link takes you ${inlineMath('10 cm')} across and the second ${inlineMath('10 cm')} up. The
          hand lands at <b>${inlineMath('(10, 10) cm')}</b>.`,
      ),
      derivation('How do the triangles give these equations?', [
        `Turn on <b>Show triangles and measurements</b>. Each coloured link is the longest side of a right
          triangle. The dashed sides give its horizontal and vertical displacements,
          ${inlineMath('Δ<var>x</var>')} and ${inlineMath('Δ<var>y</var>')}. Left and down count as negative.`,
        `Let ${inlineMath('<var>θ</var>')} be the angle from the positive ${axis(
          'x',
        )} direction and ${inlineMath('<var>L</var>')} the link length. The ratios are ${inlineMath(
          'cos <var>θ</var> = Δ<var>x</var> / <var>L</var>',
        )} and ${inlineMath(
          'sin <var>θ</var> = Δ<var>y</var> / <var>L</var>',
        )}. Multiply by ${inlineMath('<var>L</var>')} to get ${inlineMath(
          'Δ<var>x</var> = <var>L</var> cos <var>θ</var>',
        )} and ${inlineMath('Δ<var>y</var> = <var>L</var> sin <var>θ</var>')}.`,
        `Use ${inlineMath('<var>θ</var> = <var>q</var><sub>1</sub>')} for link 1 and
          ${inlineMath('<var>θ</var> = <var>q</var><sub>1</sub> + <var>q</var><sub>2</sub>')} for link 2. Add
          the blue and orange horizontal terms for ${axis('x')}, and the vertical terms for ${axis('y')}.`,
      ]),
    ],
    lab('fk-triangles'),
  ],
  [
    'Inverse kinematics',
    'One point, two elbows',
    [
      `<p>Start with the hand target and work backward to the joint angles. Pick the target at
        ${inlineMath('(10, 10) cm')} and flip the elbow in the diagram.</p>`,
      definitions('en', [
        [inlineMath('<var>x</var>, <var>y</var>'), 'Target hand coordinates from the shoulder in centimetres.'],
        [
          inlineMath('<var>q</var><sub>1</sub>, <var>q</var><sub>2</sub>'),
          'Shoulder angle from the horizontal and forearm angle relative to the upper arm, respectively.',
        ],
        [
          inlineMath('<var>L</var><sub>1</sub>, <var>L</var><sub>2</sub>'),
          `Lengths of the upper arm and forearm. Each is ${inlineMath('10 cm')} here.`,
        ],
        [
          inlineMath('<var>c</var>, arccos, ±'),
          `The formula gives ${inlineMath('<var>c</var> = cos <var>q</var><sub>2</sub>')}. Arccos recovers the
            angle magnitude. The two signs give the two elbow bends where both are possible.`,
        ],
        [
          inlineMath('<var>α</var>, <var>β</var>'),
          `On the left, ${inlineMath('<var>α</var>')} points from the shoulder to the target. On the right,
            ${inlineMath('<var>β</var>')} points from the shoulder to the hand with the upper arm pointing
            straight right and the elbow still bent by the same amount. Measure both angles from horizontal
            right. Counterclockwise angles are positive.`,
        ],
        [
          inlineMath('atan2(<var>y</var>, <var>x</var>)'),
          `Signed angle from the positive ${axis('x')}-axis for a point ${inlineMath('(<var>x</var>, <var>y</var>)')}.
            The vertical coordinate goes first and the horizontal coordinate goes second.`,
        ],
      ]),
      question(
        'Can two different poses reach the same point?',
        `Yes. Both ${inlineMath('(0°, 90°)')} and ${inlineMath('(90°, −90°)')} put the hand at
          ${inlineMath('(10, 10) cm')}. On the robot, check which configuration stays within the joint limits.`,
      ),
      derivation(
        'How do we work out the two joint angles?',
        [
          `Turn on <b>Show triangles</b>. On the left, the dashed side from shoulder to target has length
            ${inlineMath('<var>r</var>')}, with
            ${inlineMath('<var>r</var><sup>2</sup> = <var>x</var><sup>2</sup> + <var>y</var><sup>2</sup>')}.
            The angle inside the triangle at the elbow is ${inlineMath('180° − |<var>q</var><sub>2</sub>|')}.
            The bars give the magnitude of the bend. The law of cosines gives
            ${cosineRule}.`,
          `Isolate ${inlineMath('cos <var>q</var><sub>2</sub>')} to get ${inlineMath('<var>c</var>')}. Taking
            ${inlineMath('arccos(<var>c</var>)')} gives the size of the bend, and both signs give the same
            cosine. With ${inlineMath('10 cm')} links and a target at ${inlineMath('(10, 10) cm')},
            ${inlineMath('<var>c</var> = 0')}, so ${inlineMath('<var>q</var><sub>2</sub> = ±90°')}.`,
          `The target direction on the left is
            ${inlineMath('<var>α</var> = atan2(<var>y</var>, <var>x</var>)')}. The hand direction on the right
            is ${inlineMath('<var>β</var> = atan2(<var>y</var><sub>0</sub>, <var>x</var><sub>0</sub>)')},
            where ${inlineMath('<var>x</var><sub>0</sub>')} and ${inlineMath('<var>y</var><sub>0</sub>')} are
            the hand coordinates in the right diagram. Rotate the shoulder by the angle difference
            ${inlineMath('<var>q</var><sub>1</sub> = <var>α</var> − <var>β</var>')}.`,
        ],
        inverseKinematics,
      ),
    ],
    lab('ik-triangles'),
  ],
  [
    'Workspace',
    'Can the arm reach every target?',
    [
      `<p>For this ideal arm with unrestricted joints, a target at distance ${inlineMath('<var>r</var>')} from
        the shoulder is reachable when</p>`,
      workspace,
      '<p>Joint limits, obstacles and a required palm orientation can narrow the workspace. Try the far ' +
        'target in the diagram.</p>',
      definitions('en', [
        [inlineMath('<var>L</var><sub>1</sub>, <var>L</var><sub>2</sub>'), 'Lengths of the upper arm and forearm.'],
        [
          inlineMath('|<var>L</var><sub>1</sub> − <var>L</var><sub>2</sub>|') +
            ' and ' +
            inlineMath('<var>L</var><sub>1</sub> + <var>L</var><sub>2</sub>'),
          'Shortest and longest possible reach. The bars take the absolute value of the difference.',
        ],
        ['Workspace', 'The set of points the hand can reach.'],
      ]),
      question(
        `What happens at the ${inlineMath('20 cm')} limit?`,
        `The two ${inlineMath('10 cm')} links line up. At this <b>singularity</b>, the hand loses one
          direction of instantaneous motion. The far target lies beyond that limit.`,
      ),
      derivation('Where do the reach limits come from?', [
        `Straighten the elbow and both links point in the same direction. Their lengths add to give the
          farthest reach, ${inlineMath('<var>L</var><sub>1</sub> + <var>L</var><sub>2</sub>')}. Fold the elbow
          all the way and the links point in opposite directions. The nearest reach is their absolute
          difference, ${inlineMath('|<var>L</var><sub>1</sub> − <var>L</var><sub>2</sub>|')}.`,
        `As the elbow bends, the distance changes continuously between these two limits. In the ideal arm,
          turning the shoulder lets you reach any direction at that distance. With two ${inlineMath('10 cm')}
          links, ${inlineMath('0 cm ≤ <var>r</var> ≤ 20 cm')}, so the ${inlineMath('25 cm')} target is
          ${inlineMath('5 cm')} beyond reach.`,
      ]),
    ],
    lab('ik'),
  ],
  [
    'Motion',
    'Give the joints time to move',
    [
      '<p>IK supplies a candidate endpoint. To reach it over time, a planner chooses intermediate joint ' +
        'targets and respects speed limits.</p>',
      referenceAngle('start', 'goal'),
      definitions('en', [
        ['IK', 'Inverse kinematics finds joint angles for a target hand pose.'],
        [
          inlineMath('<var>q</var><sub><var>r</var></sub>(<var>t</var>)'),
          `Reference joint angle at time ${inlineMath('<var>t</var>')}. Apply the same rule to each joint.`,
        ],
        [
          inlineMath('<var>q</var><sub>start</sub>, <var>q</var><sub>goal</sub>'),
          'Starting angle and goal angle for that joint.',
        ],
        [
          inlineMath('<var>s</var>(<var>t</var>)'),
          'Fraction of the planned change at time t, from 0 at the start to 1 at the goal.',
        ],
      ]),
      question(
        'If the endpoint clears the table, does the whole move clear it?',
        'Check the whole path. Smoothly changing the joint angles can make the hand trace a curve, and an arm ' +
          'link can get close to the table along the way.',
      ),
    ],
    table,
  ],
  [
    'Feedback control',
    'Measure the gap. Correct it.',
    [
      `<p>A joint sensor measures the current angle ${inlineMath('<var>q</var>')}. The controller compares it
        with the reference ${inlineMath('<var>q</var><sub><var>r</var></sub>')} and commands the actuator. The
        next measurement closes the loop.</p>`,
      feedback,
      '<p>In this model, each step removes half the remaining angle error. Disturb the joint and watch the ' +
        'next correction.</p>',
      definitions('en', [
        [
          inlineMath('<var>q</var>, <var>q</var><sub><var>r</var></sub>'),
          'Measured and reference angles in the same units.',
        ],
        [inlineMath('<var>e</var>, <var>v</var>'), 'Signed angular error and commanded angular velocity.'],
        [
          inlineMath('<var>K</var><sub><var>p</var></sub>'),
          'Proportional gain. It sets how much angular velocity the controller commands per unit of angular ' +
            'error.',
        ],
      ]),
      question(
        'What happens to the command as the joint gets closer?',
        `The error ${inlineMath('<var>e</var>')} gets smaller, so the controller asks for a lower speed. At
          the target, the ideal controller commands zero speed.`,
      ),
    ],
    lab('control'),
  ],
  [
    'Studio practical',
    'Measure a reach in pyCub',
    [
      `<p>In Studio, open <b>Normal Mode</b> and start with the Cartesian ball example. With its initialized
        <code>client</code>, try a ${inlineMath('2 cm')} lift in the world frame.</p>`,
      reachCode,
      question(
        'What does the printed number tell you?',
        `The signed error along ${axis('z')} in metres. The example imports <code>Pose</code>. To check the
          entire reach, compare ${axis('x')}, ${axis('y')} and orientation as well.`,
      ),
    ],
    studio,
  ],
  [
    'Check your understanding',
    'Diagnose a missed reach',
    [
      '<p>The solver returns angles, but the hand stops short of the ball.</p>',
      question(
        'Which measurement would you check first?',
        'Use <b>forward kinematics</b> on the proposed angles to check where the hand should end up. Then compare ' +
          'the requested and measured angles. If the angles differ, check for contact or an unfinished move.',
      ),
      question(
        'What needs updating if the ball moves?',
        'Update the hand pose you want at contact, then solve inverse kinematics for that pose.',
      ),
    ],
    scene,
  ],
];
const children = [
  [
    'Robot adventure',
    'Can you reach the <em>red ball?</em>',
    [
      '<p>Meet iCub. It has a shoulder, an elbow and a hand, just like you. In Exercise 1, your mission is to ' +
        'help iCub push the ball off the table. Which way should its hand go?</p>',
      prompt('Join in.', 'Hold one arm in front of you and make a pretend robot hand.'),
    ],
    scene,
  ],
  [
    'Meet your robot arm',
    'Where does your arm bend?',
    [
      '<p>Touch your shoulder with your other hand. Now touch your elbow. These bendy places are called ' +
        '<b>joints</b>.</p>',
      '<p>Hold your upper arm still. Bend only your elbow. Watch where your fingers go!</p>',
      question(
        'Do your fingers move in a straight line?',
        'They sweep around your elbow in a curve. Try the bend again and follow your fingers with your eyes.',
      ),
    ],
    table,
  ],
  [
    'Guess and try',
    'Where will the hand go?',
    [
      '<p>The blue stick is the upper arm. The orange stick is the forearm. The little white dot at the end ' +
        'is the hand.</p>',
      '<p>Guess where the dot will go when you turn the elbow. Now move the elbow slider.</p>',
      question(
        'How do the bends tell you where the hand will land?',
        'Follow both sticks from the shoulder to the white dot. Finding the hand from the bends is called ' +
          '<b>forward kinematics</b>.',
      ),
    ],
    lab('fk'),
  ],
  [
    'Reach for it',
    'Pick a spot for the ball',
    [
      '<p>Pick a ball spot and watch the arm bend to reach it. Can the elbow point another way while the hand ' +
        'stays on the same spot?</p>',
      prompt('Try it.', 'Press “Flip elbow.” Can you make both shapes with two pencils?'),
      question(
        'Can the elbow flip while the hand stays on the ball?',
        'Yes. Try a ball within reach. Two different bends can land the hand on the same spot. Finding those ' +
          'bends is called <b>inverse kinematics</b>.',
      ),
    ],
    lab('ik'),
  ],
  [
    'Stretch test',
    'What if the ball is too far?',
    [
      '<p>Pick “Far away.” Stretch your own arm as long as it goes. Can another bend make your arm ' +
        'longer?</p>',
      question(
        'What could help?',
        'Bring the ball closer! Pick “Near” to try again. The two sticks stay the same length.',
      ),
    ],
    lab('ik'),
  ],
  [
    'Look and fix',
    'A little closer each time',
    [
      '<p>The robot wants its arm to point at the flag. Press “Take a step.” See how the hand gets ' +
        'closer?</p>',
      '<p>Now press “Give it a nudge” to throw the robot off course! Then try another step.</p>',
      question(
        'Did the robot still get closer to the flag after the nudge? Do you know why?',
        'Yes! It checks where its hand is now and adjusts its next move. That is called <b>feedback</b>.',
      ),
    ],
    lab('control'),
  ],
];
const clip = (cs) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-1.jpg"
    aria-label="${cs ? 'Ukázka odstrčení míčku' : 'Example ball push'}">
    <source src="assets/exercise-1.mp4" type="video/mp4">
  </video>
  <figcaption>${
    cs
      ? 'Cvičení 1 · Záznam ze simulátoru pyCub · Poloviční rychlost'
      : 'Exercise 1 · Simulator recording from pyCub · Half speed'
  }</figcaption>
</figure>`;
const exerciseDir = '../../../exercises/exercise_1/';
const source = (file, label) => `<a href="${exerciseDir}${file}">${label}</a>`;
university.push(
  ...studentControls(false, photo),
  [
    'Exercise 1 · Push the Ball',
    'Plan the contact',
    [
      '<p>The ball starts in the same place on every run. Choose a push direction and place the right hand on ' +
        'the opposite side of the ball. Plan an approach above the tabletop, then a stroke through the contact ' +
        'point.</p>',
      '<p>With <b>joint control</b>, choose joint angles and use forward kinematics to check the hand path. With ' +
        '<b>Cartesian control</b>, choose hand poses and let inverse kinematics find joint targets.</p>',
      question(
        'Where should the hand be just before contact?',
        'Place it on the side opposite the push direction so the stroke passes through the ball. Check ' +
          'clearance for the forearm as well as the hand.',
      ),
    ],
    clip(false),
  ],
  [
    'Push direction',
    'Choose an edge before you push',
    [
      '<p>This top-down model treats the ball as a point that rolls straight for a set distance. Choose an ' +
        'edge to place the hand on the opposite side.</p>',
      `<aside>Try the same ${inlineMath('30 cm')} roll toward the top and bottom edges. Then find the smallest
        setting that clears each edge.</aside>`,
      '<p>In the simulator, contact speed and friction affect how far the ball rolls.</p>',
    ],
    lab('push'),
  ],
  [
    'Exercise 1 · Assignment',
    'Push the ball as far as you can',
    [
      `<p>In pyCub Studio’s <b>Normal Mode</b>, open <b>Examples &amp; Exercises → Course Exercises (1–5) →
        Exercise 1</b>. Implement <code>push_the_ball(client)</code> in
        ${source('exercise_1.py', 'exercise_1.py')}.</p>`,
      '<p>Push the ball as far as possible from the table. The ball starts in the same place every time. Use ' +
        'joint position or Cartesian control with the supplied client. Keep the function and file names and ' +
        'leave gravity on.</p>',
      `<p>Keep the robot clear of the table and limit joint speed to ${inlineMath('10 rad/s')}. Robot
        self-contact is allowed.</p>`,
      `<p>${exerciseBrief(1)}</p>`,
    ],
    steps(
      [
        'Return as soon as the movement finishes. Skip extra <code>sleep()</code> or ' +
          '<code>update_simulation()</code> calls after the push.',
        `Select <b>Run Exercise Tester</b>. It advances the simulation by 2 seconds and measures the shortest
          gap ${inlineMath('<var>d</var>')} from the ball to any part of the table in metres.`,
        `Earn twice the distance in points, up to 3 points. A gap of ${inlineMath('1.5 m')} earns all 3 points.`,
      ],
      'Test your push',
    ),
  ],
);
children.push(
  ...kidControls(false, controlPhoto, lab, studio),
  [
    'Simulator example',
    'Which way will the ball roll?',
    [
      '<p>Point to the edge you think the ball will roll over. Play the clip and watch where iCub puts its ' +
        'hand before the push.</p>',
      '<aside>Could you move the right arm into a similar position with the buttons?</aside>',
    ],
    clip(false),
  ],
  [
    'Try a push',
    'Which edge is easiest to reach?',
    [
      '<p>Aim at an edge of the table. The blue hand moves behind the ball, ready to push.</p>',
      '<aside>Press <b>Try the push</b>. Can the same push send the ball over one edge and leave it on the ' +
        'table when you aim at another?</aside>',
    ],
    lab('push'),
  ],
  [
    'Exercise 1 · Click-only challenge',
    'Push the ball with buttons',
    [
      '<p>You can push the ball in the simplest pyCub Studio mode, <b>Kid GUI (Buttons)</b>, just by ' +
        'clicking. Switch to Studio, choose <b>Table with a ball</b> and click <b>Restart World</b>.</p>',
      `<aside>Try your own moves first. Which buttons bring the right hand behind the ball? Let each move
        finish before trying the next. Check <b>Hits</b> and <b>After ${inlineMath('2 s')}</b>, measured two
        simulated seconds after the last touch.</aside>`,
      question(
        'What counts as a hit?',
        'The robot touched the ball. Watch where the ball goes and try for a clean push with the arm clear of ' +
          'the table.',
      ),
      '<p>Finished, or was this too easy? Go to the next slide and try moving the robot with Scratch ' +
        'blocks.</p>',
    ],
    movementSolution(
      'Show one way to push the ball',
      [
        `Choose <b>Medium</b> speed and a <b>${inlineMath('30°')}</b> step. In <b>Right arm → Shoulder out /
          in</b>, click <b>In</b>.`,
        `Choose <b>${inlineMath('5°')}</b>. In <b>Body → Turn body</b>, click <b>Right</b>.`,
        `Choose <b>${inlineMath('15°')}</b>. In <b>Right arm → Elbow</b>, click <b>Straighten</b>.`,
        `Choose <b>${inlineMath('30°')}</b> again and click <b>Right</b> in <b>Body → Turn body</b> to sweep
          the ball sideways.`,
      ],
      'Restart the world before trying these moves.',
    ),
  ],
  ...kidProgramming(false, controlPhoto),
);

const csScene = photo(
  'robot',
  'Modrobílý iCub před stolem s červeným míčkem',
  'Simulátor pyCub · Červený míček na stole před iCubem',
);
const csTable = photo(
  'table',
  'Pohled přes stůl na míček a paže robota',
  'Simulátor pyCub · Pohled zboku na ohnutou paži',
);
const csStudio = photo(
  'studio-cs',
  'Úvodní obrazovka Studia s dětským ovládáním vlevo nahoře a normálním režimem vlevo dole',
  'pyCub Studio · Výběr režimu',
);
const universityCs = [
  [
    'Řízení robotů',
    'Jak robot dosáhne <em>na míček?</em>',
    [
      '<p>Aby iCub odstrčil míček, musí přivést ruku na správné místo a pohnout jí správným směrem. Robot ale ' +
        'ovládá jednotlivé klouby. Jak z cíle pro ruku vytvoří pohyb?</p>',
      '<p class="route">Přímá kinematika · Inverzní kinematika · Zpětná vazba</p>',
      definitions('cs', [
        ['Přímá kinematika', 'Z úhlů kloubů vypočítá, kde je ruka.'],
        ['Inverzní kinematika', 'Z požadované polohy a orientace ruky vypočítá potřebné úhly kloubů.'],
        ['Zpětná vazba', 'Robot změří výsledek pohybu a podle něj opraví další povel.'],
      ]),
    ],
    csScene,
  ],
  [
    'Model paže',
    'Jak popsat stejnou polohu paže?',
    [
      `<p>V <b>kloubovém prostoru</b> popíšeme držení paže seznamem úhlů kloubů. V našem rovinném modelu je
        ${inlineMath('<var>q</var><sub>1</sub>')} úhel nadloktí vůči vodorovné ose a
        ${inlineMath('<var>q</var><sub>2</sub>')} úhel předloktí vůči nadloktí.</p>`,
      `<p>V <b>kartézských souřadnicích</b> udáme polohu ruky hodnotami ${axis('x')} a ${axis(
        'y',
      )} měřenými od ramene. V prostoru nás u ruky vedle polohy zajímá i orientace.</p>`,
      definitions('cs', [
        [
          'Kloubový prostor',
          'Množina všech konfigurací kloubů. Jeden bod v tomto prostoru udává po jednom úhlu pro každý ' +
            'pohyblivý kloub.',
        ],
        [
          'Kartézské souřadnice',
          'V diagramu udává x vodorovnou a y svislou vzdálenost ruky od ramene se znaménkem podle směru.',
        ],
      ]),
      question(
        'Které články se otočí, když pohnete jen ramenem?',
        'Oba. Paže s sebou nese loket i předloktí. Posuňte jezdec ramene a ponechte úhel v lokti stejný.',
      ),
    ],
    lab('fk'),
  ],
  [
    'Přímá kinematika',
    'Kde ruka skončí?',
    [
      `<p>Každý článek přidá svůj příspěvek k celkovému posunutí. Předloktí svírá s osou&nbsp;${axis(
        'x',
      )} úhel ${inlineMath(
        '<var>q</var><sub>1</sub> + <var>q</var><sub>2</sub>',
      )}, protože pohyb ramene otočí i předloktí.</p>`,
      forwardKinematics,
      definitions('cs', [
        [inlineMath('<var>x</var>, <var>y</var>'), 'Vodorovná a svislá souřadnice ruky v centimetrech od ramene.'],
        [
          inlineMath('<var>q</var><sub>1</sub>, <var>q</var><sub>2</sub>'),
          'Úhel nadloktí vůči vodorovné ose a úhel předloktí vůči nadloktí.',
        ],
        [
          inlineMath('<var>L</var><sub>1</sub>, <var>L</var><sub>2</sub>'),
          `Délky nadloktí a předloktí. V modelu mají obě ${inlineMath('10 cm')}.`,
        ],
        [
          inlineMath('cos, sin'),
          `Kosinus udává vodorovný a sinus svislý podíl délky článku při úhlu měřeném od osy ${axis('x')}.`,
        ],
      ]),
      question(
        `Oba články měří ${inlineMath('10 cm')}. Kde skončí ruka při úhlech ${inlineMath('(0°; 90°)')}?`,
        `První článek vede ${inlineMath('10 cm')} vodorovně, druhý ${inlineMath('10 cm')} nahoru. Ruka skončí
          v bodě <b>${inlineMath('(10; 10) cm')}</b>.`,
      ),
      derivation('Jak odvodíme rovnice z trojúhelníků?', [
        `Zapněte <b>Zobrazit trojúhelníky a hodnoty</b>. Každý barevný článek je přepona pravoúhlého
          trojúhelníku. Čárkované strany ukazují vodorovný posun ${inlineMath('Δ<var>x</var>')} a svislý posun
          ${inlineMath('Δ<var>y</var>')}. Vlevo a dolů jsou posuny záporné.`,
        `Označme ${inlineMath('<var>θ</var>')} úhel od kladného směru osy ${axis('x')} a
          ${inlineMath('<var>L</var>')} délku článku. Platí
          ${inlineMath('cos <var>θ</var> = Δ<var>x</var> / <var>L</var>')} a
          ${inlineMath('sin <var>θ</var> = Δ<var>y</var> / <var>L</var>')}. Vynásobením délkou
          ${inlineMath('<var>L</var>')} dostaneme
          ${inlineMath('Δ<var>x</var> = <var>L</var> cos <var>θ</var>')} a
          ${inlineMath('Δ<var>y</var> = <var>L</var> sin <var>θ</var>')}.`,
        `Pro první článek použijeme ${inlineMath('<var>θ</var> = <var>q</var><sub>1</sub>')} a pro druhý
          ${inlineMath('<var>θ</var> = <var>q</var><sub>1</sub> + <var>q</var><sub>2</sub>')}. Sečtením
          modrého a oranžového vodorovného posunu dostaneme ${axis('x')}, sečtením svislých posunů dostaneme
          ${axis('y')}.`,
      ]),
    ],
    lab('fk-triangles'),
  ],
  [
    'Inverzní kinematika',
    'Jeden cíl, dvě polohy lokte',
    [
      `<p>Začněte cílovým bodem ruky a dopočítejte úhly kloubů. V diagramu zvolte bod
        ${inlineMath('(10; 10) cm')} a přepněte polohu lokte.</p>`,
      definitions('cs', [
        [inlineMath('<var>x</var>, <var>y</var>'), 'Cílové souřadnice ruky v centimetrech od ramene.'],
        [
          inlineMath('<var>q</var><sub>1</sub>, <var>q</var><sub>2</sub>'),
          'Úhel nadloktí vůči vodorovné ose a úhel předloktí vůči nadloktí.',
        ],
        [
          inlineMath('<var>L</var><sub>1</sub>, <var>L</var><sub>2</sub>'),
          `Délky nadloktí a předloktí. V modelu mají obě ${inlineMath('10 cm')}.`,
        ],
        [
          inlineMath('<var>c</var>, arccos, ±'),
          `Vzorec vypočte ${inlineMath('<var>c</var> = cos <var>q</var><sub>2</sub>')}. Arkuskosinus určí
            velikost úhlu. Obě znaménka dávají dvě polohy lokte, pokud jsou obě možné.`,
        ],
        [
          inlineMath('<var>α</var>, <var>β</var>'),
          `Vlevo ukazuje ${inlineMath('<var>α</var>')} směr od ramene k cíli. Vpravo ukazuje
            ${inlineMath('<var>β</var>')} směr od ramene k ruce, když nadloktí míří vodorovně doprava a loket
            zůstává stejně ohnutý. Výchozí směr pro oba úhly je vodorovně doprava. Otočení proti směru
            hodinových ručiček je kladné.`,
        ],
        [
          inlineMath('atan2(<var>y</var>, <var>x</var>)'),
          `Úhel se znaménkem od kladného směru osy ${axis('x')} k bodu ${inlineMath('(<var>x</var>, <var>y</var>)')}.
            Prvním argumentem je svislá souřadnice, druhým vodorovná.`,
        ],
      ]),
      question(
        'Lze do stejného bodu dosáhnout dvěma způsoby?',
        `Ano. Při úhlech ${inlineMath('(0°; 90°)')} i ${inlineMath('(90°; −90°)')} je ruka v bodě
          ${inlineMath('(10; 10) cm')}. U robota ověřte, které úhly se vejdou do rozsahů kloubů.`,
      ),
      derivation(
        'Jak vypočítáme oba kloubové úhly?',
        [
          `Zapněte <b>Zobrazit trojúhelníky</b>. Vlevo značí čárkovaná strana vzdálenost
            ${inlineMath('<var>r</var>')} od ramene k cíli. Platí
            ${inlineMath('<var>r</var><sup>2</sup> = <var>x</var><sup>2</sup> + <var>y</var><sup>2</sup>')}.
            Vnitřní úhel u lokte je ${inlineMath('180° − |<var>q</var><sub>2</sub>|')}, kde svislé čáry značí
            velikost ohnutí bez znaménka. Z kosinové věty dostaneme
            ${cosineRule}.`,
          `Z rovnice vyjádříme ${inlineMath('cos <var>q</var><sub>2</sub>')} jako
            ${inlineMath('<var>c</var>')}. Funkce ${inlineMath('arccos(<var>c</var>)')} udává velikost ohnutí.
            Kosinus má stejnou hodnotu pro obě znaménka úhlu. Pro články délky ${inlineMath('10 cm')} a cíl
            ${inlineMath('(10; 10) cm')} vyjde ${inlineMath('<var>c</var> = 0')}, takže
            ${inlineMath('<var>q</var><sub>2</sub> = ±90°')}.`,
          `Směr k cíli vlevo je ${inlineMath(
            '<var>α</var> = atan2(<var>y</var>, <var>x</var>)',
          )}. Směr k ruce vpravo je ${inlineMath(
            '<var>β</var> = atan2(<var>y</var><sub>0</sub>, <var>x</var><sub>0</sub>)',
          )}, kde ${inlineMath('<var>x</var><sub>0</sub>')} a ${inlineMath(
            '<var>y</var><sub>0</sub>',
          )} jsou souřadnice ruky v pravém nákresu. Rameno otočíme o rozdíl úhlů ${inlineMath(
            '<var>q</var><sub>1</sub> = <var>α</var> − <var>β</var>',
          )}.`,
        ],
        inverseKinematics,
      ),
    ],
    lab('ik-triangles'),
  ],
  [
    'Pracovní prostor',
    'Kam až paže dosáhne?',
    [
      `<p>U ideální paže bez omezení kloubů lze dosáhnout do vzdálenosti ${inlineMath('<var>r</var>')} od
        ramene, pokud platí</p>`,
      workspace,
      '<p>Rozsahy kloubů, překážky i předepsaná orientace dlaně mohou dosah omezit. V diagramu zvolte ' +
        '„Daleko“.</p>',
      definitions('cs', [
        [inlineMath('<var>L</var><sub>1</sub>, <var>L</var><sub>2</sub>'), 'Délky nadloktí a předloktí.'],
        [
          inlineMath('|<var>L</var><sub>1</sub> − <var>L</var><sub>2</sub>|') +
            ' a ' +
            inlineMath('<var>L</var><sub>1</sub> + <var>L</var><sub>2</sub>'),
          'Nejmenší a největší možný dosah. Svislé čáry značí absolutní hodnotu rozdílu.',
        ],
        ['Pracovní prostor', 'Množina bodů, do kterých ruka dosáhne.'],
      ]),
      question(
        `Co se stane na hranici dosahu ${inlineMath('20 cm')}?`,
        'Oba deseticentimetrové články leží v jedné přímce. V této <b>singularitě</b> ztrácí ruka jeden směr ' +
          'okamžitého pohybu. Vzdálený cíl leží až za touto hranicí.',
      ),
      derivation('Jak odvodíme hranice dosahu?', [
        `Při nataženém lokti míří oba články stejným směrem. Součet jejich délek dává největší dosah
          ${inlineMath('<var>L</var><sub>1</sub> + <var>L</var><sub>2</sub>')}. Při úplném ohnutí lokte míří
          články proti sobě. Nejmenší dosah je absolutní hodnota rozdílu délek
          ${inlineMath('|<var>L</var><sub>1</sub> − <var>L</var><sub>2</sub>|')}.`,
        `Při ohýbání lokte se vzdálenost plynule mění mezi oběma mezemi. Otočením ramene může ideální paže
          dosáhnout do této vzdálenosti v libovolném směru. Pro dva články délky ${inlineMath('10 cm')} platí
          ${inlineMath('0 cm ≤ <var>r</var> ≤ 20 cm')}, takže cíl ve vzdálenosti ${inlineMath('25 cm')} leží
          ${inlineMath('5 cm')} mimo dosah.`,
      ]),
    ],
    lab('ik'),
  ],
  [
    'Plánování pohybu',
    'Jak se dostat do cílové polohy?',
    [
      '<p>Inverzní kinematika poskytne cílovou konfiguraci. Plánovač doplní průběžné cíle pro klouby tak, aby ' +
        'dodržel omezení rychlosti.</p>',
      referenceAngle('poč', 'cíl'),
      definitions('cs', [
        [
          inlineMath('<var>q</var><sub><var>r</var></sub>(<var>t</var>)'),
          `Požadovaný úhel kloubu v čase ${inlineMath('<var>t</var>')}. Stejné pravidlo platí pro každý kloub.`,
        ],
        [
          inlineMath('<var>q</var><sub>poč</sub>, <var>q</var><sub>cíl</sub>'),
          'Počáteční a cílový úhel daného kloubu.',
        ],
        [inlineMath('<var>s</var>(<var>t</var>)'), 'Díl plánované změny v čase t, od 0 na začátku do 1 v cíli.'],
      ]),
      question(
        'Stačí, že je ruka v cíli nad stolem?',
        'Ověřte celou dráhu. I při plynulé změně úhlů může ruka opisovat oblouk a některá část paže se cestou ' +
          'může přiblížit ke stolu.',
      ),
    ],
    csTable,
  ],
  [
    'Zpětnovazební řízení',
    'Změřit odchylku a opravit pohyb',
    [
      `<p>Snímač změří úhel ${inlineMath('<var>q</var>')}. Regulátor ho porovná s požadovaným úhlem
        ${inlineMath('<var>q</var><sub><var>r</var></sub>')} a zadá pohonu rychlost. Další měření uzavře
        zpětnovazební smyčku.</p>`,
      feedback,
      '<p>V tomto modelu zmenší každý krok zbývající odchylku na polovinu. Vychylte paži a sledujte další ' +
        'korekci.</p>',
      definitions('cs', [
        [
          inlineMath('<var>q</var>, <var>q</var><sub><var>r</var></sub>'),
          'Naměřený a požadovaný úhel ve stejných jednotkách.',
        ],
        [inlineMath('<var>e</var>, <var>v</var>'), 'Úhlová odchylka se znaménkem a požadovaná úhlová rychlost.'],
        [
          inlineMath('<var>K</var><sub><var>p</var></sub>'),
          'Proporcionální zesílení. Určuje, jak velkou rychlost regulátor zadá na jednotku úhlové odchylky.',
        ],
      ]),
      question(
        'Jak se mění příkaz, když se kloub blíží k cíli?',
        `Odchylka ${inlineMath('<var>e</var>')} se zmenšuje, a proto regulátor žádá menší rychlost. V cíli je
          požadovaná rychlost nulová.`,
      ),
    ],
    lab('control'),
  ],
  [
    'Vyzkoušejte ve Studiu',
    'Změřte zdvih ruky',
    [
      `<p>Ve Studiu otevřete <b>Normální režim</b> a příklad s míčkem řízeným v kartézských souřadnicích. S
        připraveným objektem <code>client</code> zvedněte ruku o ${inlineMath('2 cm')} podél světové
        osy&nbsp;${axis('z')}.</p>`,
      reachCode,
      question(
        'Co říká vypsané číslo?',
        `Udává odchylku podél osy&nbsp;${axis('z')} v metrech včetně znaménka. Příklad importuje třídu
          <code>Pose</code>. Pro kontrolu celé polohy porovnejte také ${axis('x')}, ${axis('y')} a orientaci
          ruky.`,
      ),
    ],
    csStudio,
  ],
  [
    'Ověřte si porozumění',
    'Proč se ruka zastavila před cílem?',
    [
      '<p>Výpočet vrátil kloubové úhly, ale ruka na míček nedosáhla.</p>',
      question(
        'Co zkontrolujete jako první?',
        '<b>Přímou kinematikou</b> zjistěte, kam by ruka měla při vypočtených úhlech dosáhnout. Pak porovnejte ' +
          'požadované a skutečné úhly. Pokud se liší, ověřte kontakt s překážkou nebo zda pohyb doběhl.',
      ),
      question(
        'Co změníte, když se míček posune?',
        'Upravte cílovou polohu a orientaci ruky pro kontakt s míčkem. Pro tento nový cíl znovu vyřešte ' +
          'inverzní kinematiku.',
      ),
    ],
    csScene,
  ],
  ...studentControls(true, photo),
  [
    'Cvičení 1 · Odstrčení míčku',
    'Naplánujte kontakt s míčkem',
    [
      '<p>Míček začíná vždy na stejném místě. Zvolte směr, kterým ho chcete odstrčit. Naplánujte přiblížení ' +
        'pravé ruky z opačné strany nad deskou stolu a pak pohyb přes místo dotyku.</p>',
      '<p>Při <b>řízení v kloubových souřadnicích</b> zvolte úhly a přímou kinematikou ověřte dráhu ruky. Při ' +
        '<b>kartézském řízení</b> zadávejte polohu a orientaci ruky. Cílové úhly určí inverzní kinematika.</p>',
      question(
        'Kde má být ruka těsně před dotykem?',
        'Na opačné straně míčku, než kam ho chcete odstrčit. Zkontrolujte odstup od stolu u ruky i předloktí.',
      ),
    ],
    clip(true),
  ],
  [
    'Směr odstrčení',
    'Před odstrčením zvolte okraj',
    [
      '<p>V tomto modelu shora se míček chová jako bod, který se kutálí rovně o nastavenou vzdálenost. ' +
        'Výběrem okraje nastavíte ruku na protilehlou stranu míčku.</p>',
      `<aside>Zkuste stejný dojezd ${inlineMath('30 cm')} směrem k hornímu a dolnímu okraji. Pak najděte
        nejmenší nastavení, se kterým míček přejede přes každý okraj.</aside>`,
      '<p>V simulátoru závisí dojezd míčku na rychlosti při dotyku a na tření.</p>',
    ],
    lab('push'),
  ],
  [
    'Cvičení 1 · Zadání',
    'Odstrčte míček co nejdál',
    [
      `<p>V <b>Normálním režimu</b> pyCub Studia zvolte <b>Příklady &amp; Cvičení → Course Exercises (1–5) →
        Exercise 1</b>. V souboru ${source('exercise_1.py', 'exercise_1.py')} doplňte
        <code>push_the_ball(client)</code>.</p>`,
      '<p>Odstrčte míček co nejdál od stolu. Míček začíná vždy na stejném místě. S předaným klientem použijte ' +
        'polohové nebo kartézské řízení. Zachovejte název funkce i souboru a nechte zapnutou gravitaci.</p>',
      `<p>Vyhněte se kolizi se stolem a omezte rychlost kloubů na ${inlineMath('10 rad/s')}. Vzájemný kontakt
        částí robota je povolen.</p>`,
      `<p>${exerciseBrief(1, 'cs')}</p>`,
    ],
    steps(
      [
        'Funkci ukončete hned po posledním pohybu. Po odstrčení už nevolejte <code>sleep()</code> ani ' +
          '<code>update_simulation()</code>.',
        `Klikněte na <b>Spustit tester cvičení</b>. Tester posune simulaci o 2 sekundy a změří nejkratší
          vzdálenost ${inlineMath('<var>d</var>')} mezi míčkem a libovolnou částí stolu v metrech.`,
        `Získáte dvojnásobek vzdálenosti v bodech, nejvýše 3 body. Za vzdálenost ${inlineMath('1,5 m')}
          získáte plné 3 body.`,
      ],
      'Ověřte svůj pokus',
    ),
  ],
];
const childrenCs = [
  [
    'Robotí dobrodružství',
    'Dosáhneš na <em>červený míček?</em>',
    [
      '<p>Tohle je iCub. Má rameno, loket a ruku, stejně jako ty. V prvním cvičení mu pomůžeš odstrčit míček ' +
        'ze stolu. Kudy má ruka jet?</p>',
      prompt('Přidej se!', 'Natáhni před sebe ruku a představ si, že je robotí.'),
    ],
    csScene,
  ],
  [
    'Tvoje robotí ruka',
    'Kde se ti ohýbá ruka?',
    [
      '<p>Sáhni si druhou rukou na rameno. Teď si sáhni na loket. V obou místech se potkávají kosti a můžeš ' +
        'tam rukou hýbat. Jsou to <b>klouby</b>.</p>',
      '<p>Nech rameno v klidu a ohni jen loket. Kam se posunuly špičky prstů?</p>',
      question(
        'Pohybují se prsty po rovné čáře?',
        'Opisují oblouk kolem lokte. Ohni loket ještě jednou a sleduj prsty očima.',
      ),
    ],
    csTable,
  ],
  [
    'Hádej a zkoušej',
    'Kam se posune ruka?',
    [
      '<p>Modrá tyčka vede od ramene k lokti. Oranžová vede od lokte k ruce. Ruku poznáš podle bílé tečky na ' +
        'konci.</p>',
      '<p>Tipni si, kam se tečka posune, když ohneš loket. Pak posuň jezdec „Loket“.</p>',
      question(
        'Jak z ohnutí poznáš, kde ruka skončí?',
        'Sleduj obě tyčky od ramene až k bílé tečce. Hledání polohy ruky podle ohnutí kloubů se říká ' +
          '<b>přímá kinematika</b>.',
      ),
    ],
    lab('fk'),
  ],
  [
    'Dosáhni na míček',
    'Kam dáme míček?',
    [
      '<p>Vyber místo pro míček a sleduj, jak se ruka ohne. Může loket mířit na druhou stranu a ruka přitom ' +
        'zůstat u míčku?</p>',
      prompt('Zkus to!', 'Stiskni „Otočit loket“. Dokážeš oba tvary poskládat ze dvou tužek?'),
      question(
        'Může se loket otočit a ruka zůstat u míčku?',
        'Ano. Vyber míček, na který ruka dosáhne. Dvě různá ohnutí mohou dovést ruku na stejné místo. Hledání ' +
          'těchto ohnutí se říká <b>inverzní kinematika</b>.',
      ),
    ],
    lab('ik'),
  ],
  [
    'Zkouška dosahu',
    'Co když je míček moc daleko?',
    [
      '<p>Vyber „Daleko“. Natáhni vlastní ruku, jak nejvíc můžeš. Prodlouží se, když ještě trochu ohneš ' +
        'loket?</p>',
      question(
        'Co by pomohlo?',
        'Dej míček blíž! Stiskni „Blízko“ a zkus to znovu. Obě tyčky jsou pořád stejně dlouhé.',
      ),
    ],
    lab('ik'),
  ],
  [
    'Podívej se a oprav pohyb',
    'Kousek po kousku k vlajce',
    [
      '<p>Robot chce rukou ukázat na vlajku. Stiskni „Udělat krok“. Vidíš, jak se ruka přiblížila?</p>',
      '<p>Teď stiskni „Šťouchnout“ a rozhoď robota! Potom zkus další krok.</p>',
      question(
        'Uměl se robot i po šťouchnutí přiblížit k vlajce? A víš proč?',
        'Uměl! Zjistí, kde má ruku teď, a podle toho opraví další pohyb. Tomu se říká <b>zpětná vazba</b>.',
      ),
    ],
    lab('control'),
  ],
  ...kidControls(true, controlPhoto, lab, csStudio),
  [
    'Ukázka ze simulátoru',
    'Kam se míček skutálí?',
    [
      '<p>Ukaž na okraj, přes který podle tebe míček přepadne. Pusť ukázku a sleduj, kam iCub dá ruku před ' +
        'odstrčením.</p>',
      '<aside>Zkusíš pravou ruku dostat do podobné polohy pomocí tlačítek?</aside>',
    ],
    clip(true),
  ],
  [
    'Vyzkoušej odstrčení',
    'Ke kterému okraji to jde nejsnáz?',
    [
      '<p>Zamiř k okraji stolu. Modrá ruka se přesune za míček a připraví se na odstrčení.</p>',
      '<aside>Stiskni <b>Zkus odstrčit</b>. Dokáže stejný pohyb poslat míček přes jeden okraj a při jiném ' +
        'směru ho nechat na stole?</aside>',
    ],
    lab('push'),
  ],
  [
    'Cvičení 1 · Úkol na klikání',
    'Odstrč míček tlačítky',
    [
      '<p>Míček můžeš odstrčit i v nejjednodušším režimu pyCub Studia, <b>Dětské ovládání (Tlačítka)</b>. ' +
        'Stačí klikat. Přepni do Studia, vyber <b>Stůl s míčkem</b> a klikni na <b>Restartovat svět</b>.</p>',
      `<aside>Nejdřív vymysli vlastní pohyby. Kterými tlačítky dostaneš pravou ruku za míček? Před dalším
        kliknutím počkej, až pohyb skončí. Sleduj <b>Zásahy</b> a údaj <b>Po ${inlineMath('2 s')}</b>, který
        ukazuje vzdálenost po dvou sekundách simulace od posledního dotyku.</aside>`,
      question(
        'Co se počítá jako zásah?',
        'Robot se dotkl míčku. Sleduj, kam se míček kutálí, a zkus ho odstrčit, aniž by ruka narazila do ' +
          'stolu.',
      ),
      '<p>Máš hotovo nebo je to moc snadné? Přejdi na další snímek a zkus robota rozhýbat pomocí bloků ve ' +
        'Scratchi.</p>',
    ],
    movementSolution(
      'Ukaž postup pro odstrčení míčku',
      [
        `Zvol rychlost <b>Středně</b> a krok <b>${inlineMath('30°')}</b>. V panelu <b>Pravá ruka → Rameno do
          strany / k tělu</b> klikni na <b>K tělu</b>.`,
        `Zvol <b>${inlineMath('5°')}</b>. V panelu <b>Tělo → Otáčení těla</b> klikni na <b>Doprava</b>.`,
        `Zvol <b>${inlineMath('15°')}</b>. V panelu <b>Pravá ruka → Loket</b> klikni na <b>Natáhnout</b>.`,
        `Vrať krok na <b>${inlineMath('30°')}</b> a v panelu <b>Tělo → Otáčení těla</b> klikni na
          <b>Doprava</b>. Ruka odstrčí míček do strany.`,
      ],
      'Před vyzkoušením těchto pohybů restartuj svět.',
    ),
  ],
  ...kidProgramming(true, controlPhoto),
];

buildDeck(import.meta.url, {
  number: 1,
  numberOnCover: true,
  en: { university, kids: children },
  cs: { university: universityCs, kids: childrenCs },
});
