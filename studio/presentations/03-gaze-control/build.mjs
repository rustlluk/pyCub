import {
  axis,
  buildDeck,
  definitions,
  equation,
  exerciseBrief,
  inlineMath,
  question,
  steps,
} from '../build-deck.mjs';

const shared = '../01-push-the-ball';
const exercise = '../../../exercises/exercise_3';
const paragraph = (text) => `<p>${text}</p>`;
const prompt = (text) => `<aside>${text}</aside>`;
const lab = '<div class="lab" data-lab="aim"></div>';
const cameraLab = '<div class="lab" data-lab="camera"></div>';
const photo = (path, alt, caption) => `<figure class="photo">
  <img src="${path}" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
const practiceModes = (modes) => `<dl class="practice-modes">
${modes
  .map(
    ([mode, instruction]) => `  <div>
    <dt>${mode}</dt>
    <dd>${instruction}</dd>
  </div>`,
  )
  .join('\n')}
</dl>`;
const clip = (label, caption) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-3.jpg" aria-label="${label}">
    <source src="assets/exercise-3.webm" type="video/webm">
    <source src="assets/exercise-3.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;

const clipEn = clip(
  'iCub tracking a red ball on a table',
  'Studio viewport · The blue line shows where iCub is looking. The red line shows the direction from its ' +
    'head to the ball.',
);
const clipCs = clip(
  'iCub sleduje červený míček na stole',
  'Záběr ze Studia · Modrá čára ukazuje, kam se iCub dívá. Červená čára míří od hlavy k míčku.',
);
const sharedAttentionEn = photo(
  'assets/shared-attention.webp',
  'iCub and a person tilt their heads toward a red ball on the table between them.',
  'pyCub simulator · iCub and its teammate look at the same ball.',
);
const sharedAttentionCs = photo(
  'assets/shared-attention.webp',
  'iCub a člověk sklánějí hlavu k červenému míčku na stole mezi nimi.',
  'Simulátor pyCub · iCub a jeho spoluhráč se dívají na stejný míček.',
);

const openingAngle = equation(`<mi>θ</mi><mo>=</mo><mi>atan2</mi><mo>(</mo>
<mo>‖</mo><mi class="vector" mathvariant="normal">g</mi><mo>×</mo>
  <mi class="vector" mathvariant="normal">b</mi><mo>‖</mo><mo>,</mo>
<mi class="vector" mathvariant="normal">g</mi><mo>⋅</mo><mi class="vector" mathvariant="normal">b</mi><mo>)</mo>`);

const university = [
  [
    'Exercise 3',
    'Gaze <em>control</em>',
    [
      paragraph(
        '<b>Gaze</b> is the direction iCub is looking. In Exercise 3, a ball rolls on a table and iCub turns its ' +
          'neck to keep looking at it.',
      ),
      question(
        'How can you tell when iCub is looking right at the ball?',
        'The blue line from the head and the red line to the ball point in the same direction.',
      ),
    ],
    clipEn,
  ],
  [
    'Social gaze',
    'How do we share attention?',
    [
      paragraph(
        'Eye contact can signal that you’re paying attention to someone. If they follow your gaze to the ball ' +
          'and you both know you’re looking at it together, that’s <b>joint attention</b>.',
      ),
      paragraph(
        'A robot can seem more human-like in conversation when it looks toward the face of the person it’s ' +
          'talking with.',
      ),
      question(
        'iCub turns its head toward one of two objects before moving its hand. What might this tell a ' +
          'teammate?',
        'The head turn gives the teammate a cue about which object iCub may reach for.',
      ),
    ],
    sharedAttentionEn,
  ],
  [
    'Active vision',
    'Why keep looking at the ball?',
    [
      paragraph(
        `A camera sees only a limited part of the scene. This model shows a ${inlineMath('50°')} <b>horizontal
          field of view</b>, the angle between the left and right edges of what the camera can see. Each
          <b>Correct gaze</b> click removes about half the signed error using the target direction supplied by
          the simulator.`,
      ),
      question(
        'Can a camera keep measuring the ball after it leaves the frame?',
        'Once the ball leaves the frame, image-based tracking needs to find it again. In Exercise 3 the ' +
          'simulator supplies the target direction independently of the camera image.',
      ),
    ],
    cameraLab,
  ],
  [
    'Current and desired directions',
    'Measure the gap between two rays',
    [
      paragraph(
        `Both inputs are vectors of length ${inlineMath('1')} in the simulator’s fixed coordinate frame.
          <code>head_direction</code> (${inlineMath('<var class="vector">g</var>')}) is the head’s local
          ${axis('z')}-axis rotated into the world. <code>head_ball_direction</code>
          (${inlineMath('<var class="vector">b</var>')}) points from the head to the ball.`,
      ),
      openingAngle,
      paragraph(
        `The cross-product norm gives ${inlineMath('sin <var>θ</var>')} and the dot product gives ${inlineMath(
          'cos <var>θ</var>',
        )}. Together they give the opening angle in radians.`,
      ),
      definitions('en', [
        [
          inlineMath('<var class="vector">g</var>, <var class="vector">b</var>'),
          'Unit vectors pointing along the gaze and from the head to the ball, respectively.',
        ],
        [
          inlineMath('<var>θ</var>'),
          `Unsigned angle between the rays, from ${inlineMath('0')} to ${inlineMath('<var>π</var>')}
          radians ${inlineMath('(180°)')}.`,
        ],
        [
          inlineMath('×, ‖…‖'),
          'Cross product, then vector length. For these unit vectors the result is 0 for aligned rays and 1 ' +
            'for perpendicular rays.',
        ],
        [
          inlineMath('⋅'),
          'Dot product. It is positive for acute angles, zero at a right angle, and negative for obtuse angles.',
        ],
        [
          inlineMath('atan2(<var>y</var>, <var>x</var>)'),
          'Recovers the angle from its sine and cosine, using the sign of each.',
        ],
      ]),
      question(
        `Set the ball to ${inlineMath('+20°')} and the head to ${inlineMath('+10°')}, then
          ${inlineMath('+30°')}. What stays the same?`,
        `The opening angle is ${inlineMath('10°')} both times. The signed turn changes from
          ${inlineMath('+10°')} to ${inlineMath('−10°')}. The lab shows yaw from above.`,
      ),
    ],
    lab,
  ],
  [
    'Neck joints',
    'Decide which way to turn',
    [
      paragraph(
        `An opening angle of ${inlineMath('10°')} can mean the ball is on either side of the gaze ray. The
          sign of the correction tells you which way to turn.`,
      ),
      paragraph(
        `The ball rolls in the table plane (${axis('x')}, ${axis('y')}). Even at constant height its direction
          from the head changes in 3D. <code>neck_yaw</code> turns the head sideways, and
          <code>neck_pitch</code> tilts it up or down.`,
      ),
      prompt('Test it by yourself in the simulator'),
      definitions('en', [
        [
          inlineMath('hypot(<var>x</var>, <var>y</var>)'),
          `Horizontal length of the direction vector,
            ${inlineMath('√(<var>x</var><sup>2</sup> + <var>y</var><sup>2</sup>)')}.`,
        ],
      ]),
    ],
    steps(
      [
        `<b>Azimuth</b> · ${inlineMath('atan2(<var>y</var>, <var>x</var>)')} gives the heading of a ray’s
          horizontal projection.`,
        `<b>Elevation</b> · ${inlineMath('atan2(<var>z</var>, hypot(<var>x</var>, <var>y</var>))')} gives its
          angle above or below horizontal.`,
      ],
      `Angles of a direction ${inlineMath('(<var>x</var>, <var>y</var>, <var>z</var>)')},
          with ${axis('z')} pointing up`,
    ),
  ],
  [
    'Feedback',
    'Measure, correct, repeat',
    [
      paragraph(
        'The tester supplies the latest two vectors and calls <code>gaze(...)</code> after each new ' +
          'simulation step. A controller uses the current error to choose its next correction.',
      ),
      paragraph(
        'Start with a small correction proportional to the signed error. As the rays align, the correction ' +
          'shrinks. The next measurement tells you whether the move helped.',
      ),
      paragraph(
        'The tester advances the simulation. Send a non-blocking joint command so it can keep stepping and ' +
          'measuring while the head moves.',
      ),
    ],
    steps(
      [
        'Measure the head direction and the direction to the ball.',
        'Choose a signed neck correction and issue the command.',
        'Advance physics and measure the new error.',
      ],
      'One pass through the Exercise 3 feedback loop',
    ),
  ],
  [
    'Exercise 3 · Assignment',
    'Implement gaze()',
    [
      paragraph(
        'Switch to pyCub Studio and open <b>Normal Mode (Full IDE &amp; .py)</b>. Choose <b>Examples &amp; ' +
          'Exercises → Course Exercises (1–5) → Exercise 3</b>.',
      ),
      paragraph(
        'Fill in <code>gaze(client, head_direction, head_ball_direction)</code> in ' +
          '<code>exercise_3.py</code>. Both vectors have unit length. The first is the current gaze and the ' +
          `second points from the head to the ball as it moves in ${axis('x')} and ${axis('y')}.`,
      ),
      paragraph(
        'Use the supplied client, keep the function and file names, and leave gravity on. Control the neck ' +
          'with non-blocking commands, using <code>wait=False</code> for position moves or using velocity ' +
          'control. Leave all <code>update_simulation()</code> calls to the tester.',
      ),
      paragraph(`${exerciseBrief(3)} · <a href="${exercise}/exercise_3.py">Starter file</a>`),
    ],
    photo(
      `${shared}/assets/studio.png`,
      'pyCub Studio launcher with Normal Mode at lower left',
      'pyCub Studio · Normal Mode at the lower left',
    ),
  ],
  [
    'Exercise 3 · Assignment check',
    'Track a rolling ball',
    [
      paragraph(
        'Select <b>Run Exercise Tester</b> and open <code>results.html</code>. Studio runs 3 trials and the ' +
          'standalone tester defaults to 10. Each trial lasts 10 seconds and starts at 1 point.',
      ),
      paragraph(
        'The tester measures angular error in degrees at each step. Add the penalties for the mean absolute ' +
          'error and the peak error. The minimum score per trial is 0.',
      ),
      question(
        'What can a repeating overshoot tell you?',
        'The correction may be too strong. Reduce the gain and compare the peak error after the ball changes ' +
          'direction.',
      ),
    ],
    steps(
      [
        `<b>Mean absolute error</b> · Below ${inlineMath('0.5°')} loses ${inlineMath('0%')},
          ${inlineMath('0.5°')} to below ${inlineMath('1°')} loses ${inlineMath('50%')}, ${inlineMath('1°')}
          to below ${inlineMath('5°')} loses ${inlineMath('75%')}, and ${inlineMath('5°')} or more loses
          ${inlineMath('100%')}.`,
        `<b>Peak error</b> · Below ${inlineMath('2°')} loses ${inlineMath('0%')}, ${inlineMath('2°')} to below
          ${inlineMath('5°')} loses ${inlineMath('25%')}, ${inlineMath('5°')} to below ${inlineMath('10°')}
          loses ${inlineMath('50%')}, and ${inlineMath('10°')} or more loses ${inlineMath('100%')}.`,
      ],
      'Penalties per trial',
    ),
  ],
];

const universityCs = [
  [
    'Cvičení 3',
    'Řízení <em>pohledu</em>',
    [
      paragraph(
        '<b>Směr pohledu</b> říká, kam se iCub dívá. Ve cvičení 3 se po stole kutálí míček a iCub otáčí hlavou tak, ' +
          'aby jej sledoval.',
      ),
      question(
        'Jak poznáte, že se iCub dívá přímo na míček?',
        'Modrá čára od hlavy a červená čára k míčku míří stejným směrem.',
      ),
    ],
    clipCs,
  ],
  [
    'Pohled při komunikaci',
    'Jak sdílíme pozornost?',
    [
      paragraph(
        'Oční kontakt může dát druhému najevo, že mu věnujete pozornost. Když druhý sleduje váš pohled až k ' +
          'míčku a oba víte, že se díváte na totéž, jde o <b>sdílenou pozornost</b>.',
      ),
      paragraph('Robot může při rozhovoru působit lidštěji, když se dívá do tváře člověka, se kterým mluví.'),
      question(
        'iCub se podívá na jeden ze dvou předmětů a teprve potom pohne rukou. Co z toho může člověk vedle něj ' +
          'poznat?',
        'Směr pohledu napovídá, po kterém předmětu asi iCub sáhne.',
      ),
    ],
    sharedAttentionCs,
  ],
  [
    'Aktivní vidění',
    'Proč sledovat míček pohledem?',
    [
      paragraph(
        `Kamera vidí jen omezený výřez scény. Model ukazuje <b>vodorovný zorný úhel</b> ${inlineMath('50°')}, tedy
          úhel mezi levým a pravým okrajem záběru kamery. Každé kliknutí na <b>Opravit pohled</b> zmenší
          odchylku asi na polovinu. Směr k míčku dodává simulátor.`,
      ),
      question(
        'Může kamera dál měřit polohu míčku, když zmizí ze záběru?',
        'Když míček opustí záběr, musí ho systém sledující obraz znovu najít. Ve cvičení 3 dostáváme směr k ' +
          'míčku ze simulátoru nezávisle na obraze kamery.',
      ),
    ],
    cameraLab,
  ],
  [
    'Aktuální a cílový směr',
    'Změřte úhel mezi dvěma paprsky',
    [
      paragraph(
        `Oba vstupy jsou vektory délky ${inlineMath('1')} ve společné pevné soustavě simulátoru.
          <code>head_direction</code>
          (${inlineMath('<var class="vector">g</var>')}) je lokální osa ${axis('z')} hlavy převedená do
          souřadnic světa. <code>head_ball_direction</code> (${inlineMath('<var class="vector">b</var>')})
          míří od hlavy k míčku.`,
      ),
      openingAngle,
      paragraph(
        `Velikost vektorového součinu dává ${inlineMath('sin <var>θ</var>')}, skalární součin dává ${inlineMath(
          'cos <var>θ</var>',
        )}. Z nich dostanete úhel v radiánech.`,
      ),
      definitions('cs', [
        [
          inlineMath('<var class="vector">g</var>, <var class="vector">b</var>'),
          'Jednotkové vektory ve směru pohledu a od hlavy k míčku.',
        ],
        [
          inlineMath('<var>θ</var>'),
          `Úhel mezi paprsky bez znaménka, od ${inlineMath('0')} do ${inlineMath('<var>π</var>')}
          radiánů ${inlineMath('(180°)')}.`,
        ],
        [
          inlineMath('×, ‖…‖'),
          'Vektorový součin a pak délka výsledného vektoru. Pro souběžné směry je výsledek 0, pro kolmé 1.',
        ],
        [inlineMath('⋅'), 'Skalární součin. Je kladný pro ostrý úhel, nulový pro pravý a záporný pro tupý.'],
        [inlineMath('atan2(<var>y</var>, <var>x</var>)'), 'Určí úhel ze sinu a kosinu s využitím obou znamének.'],
      ]),
      question(
        `Nastavte míček na ${inlineMath('+20°')} a hlavu na ${inlineMath('+10°')}, pak na
          ${inlineMath('+30°')}. Co se nezmění?`,
        `Úhel mezi paprsky je v obou případech ${inlineMath('10°')}. Znaménko otočení se změní z
          ${inlineMath('+10°')} na ${inlineMath('−10°')}. Obrázek ukazuje otočení hlavy při pohledu shora.`,
      ),
    ],
    lab,
  ],
  [
    'Klouby krku',
    'Určete směr otočení',
    [
      paragraph(
        `Při odchylce ${inlineMath('10°')} může být míček na kterékoli straně od směru pohledu. Znaménko
          korekce určuje, kterým směrem hlavu otočit.`,
      ),
      paragraph(
        `Míček se kutálí po stole v rovině (${axis('x')}, ${axis('y')}). I při stejné výšce míčku se směr od
          hlavy k míčku mění v prostoru. <code>neck_yaw</code> otáčí hlavou do stran, <code>neck_pitch</code>
          ji naklání nahoru nebo dolů.`,
      ),
      prompt('Vyzkoušejte si to sami v simulátoru'),
      definitions('cs', [
        [
          inlineMath('hypot(<var>x</var>, <var>y</var>)'),
          `Délka vodorovného průmětu směrového vektoru,
            ${inlineMath('√(<var>x</var><sup>2</sup> + <var>y</var><sup>2</sup>)')}.`,
        ],
      ]),
    ],
    steps(
      [
        `<b>Azimut</b> · ${inlineMath('atan2(<var>y</var>, <var>x</var>)')} udává směr průmětu paprsku do
          vodorovné roviny.`,
        `<b>Elevace</b> · ${inlineMath('atan2(<var>z</var>, hypot(<var>x</var>, <var>y</var>))')} udává úhel
          paprsku nad nebo pod vodorovnou rovinou.`,
      ],
      `Úhly směru ${inlineMath('(<var>x</var>, <var>y</var>, <var>z</var>)')}, kde osa ${axis('z')} míří nahoru`,
    ),
  ],
  [
    'Zpětná vazba',
    'Změřte, opravte, opakujte',
    [
      paragraph(
        'Po každém novém kroku simulace tester předá dva aktuální vektory funkci <code>gaze(...)</code>. ' +
          'Regulátor podle aktuální odchylky určí další korekci.',
      ),
      paragraph(
        'Začněte malou korekcí úměrnou odchylce se znaménkem. Jak se paprsky přibližují, korekce se zmenšuje. ' +
          'Další měření ukáže, zda pohyb pomohl.',
      ),
      paragraph(
        'Simulaci krokuje tester. Pošlete neblokující příkaz, aby mohl během pohybu hlavy dál krokovat a ' +
          'měřit.',
      ),
    ],
    steps(
      [
        'Změřte směr pohledu a směr k míčku.',
        'Určete korekci kloubů se znaménkem a pošlete příkaz.',
        'Proveďte krok simulace a změřte novou odchylku.',
      ],
      'Jeden průchod smyčkou zpětné vazby ve cvičení 3',
    ),
  ],
  [
    'Cvičení 3 · Zadání',
    'Doplňte funkci gaze()',
    [
      paragraph(
        'Přepněte do pyCub Studia a otevřete <b>Normální režim (Plné IDE &amp; .py)</b>. Zvolte <b>Příklady ' +
          '&amp; Cvičení → Course Exercises (1–5) → Exercise 3</b>.',
      ),
      paragraph(
        'V souboru <code>exercise_3.py</code> doplňte <code>gaze(client, head_direction, ' +
          'head_ball_direction)</code>. Oba vektory mají jednotkovou délku. První popisuje aktuální směr ' +
          `pohledu, druhý míří z hlavy k míčku, který se pohybuje v osách ${axis('x')} a ${axis('y')}.`,
      ),
      paragraph(
        'Použijte předaný objekt <code>client</code>, zachovejte název funkce i souboru a nechte zapnutou ' +
          'gravitaci. Krční klouby ovládejte neblokujícími povely pomocí <code>wait=False</code> u polohového ' +
          'řízení nebo použijte rychlostní řízení. Volání <code>update_simulation()</code> přenechte testeru.',
      ),
      paragraph(`${exerciseBrief(3, 'cs')} · <a href="${exercise}/exercise_3.py">Šablona</a>`),
    ],
    photo(
      `${shared}/assets/studio-cs.png`,
      'Úvodní obrazovka pyCub Studia, vlevo dole je Normální režim',
      'pyCub Studio · Normální režim vlevo dole',
    ),
  ],
  [
    'Cvičení 3 · Kontrola zadání',
    'Sledujte kutálející se míček',
    [
      paragraph(
        'Klikněte na <b>Spustit tester cvičení</b> a otevřete <code>results.html</code>. Studio spustí 3 ' +
          'běhy, samostatný tester ve výchozím nastavení 10. Každý běh trvá 10 sekund a je za 1 bod.',
      ),
      paragraph(
        'Tester v každém kroku měří úhlovou chybu ve stupních. Sečtěte ztráty za průměrnou absolutní a ' +
          'maximální chybu. Výsledek za každý běh je nejméně 0 bodů.',
      ),
      question(
        'Co může znamenat opakované přestřelování cíle?',
        'Korekce může být příliš silná. Snižte zesílení a porovnejte špičky chyby po změně směru pohybu ' +
          'míčku.',
      ),
    ],
    steps(
      [
        `<b>Průměrná absolutní chyba</b> · Pod ${inlineMath('0,5°')} ztráta ${inlineMath('0 %')}, od
          ${inlineMath('0,5°')} do méně než ${inlineMath('1°')} ztráta ${inlineMath('50 %')}, od
          ${inlineMath('1°')} do méně než ${inlineMath('5°')} ztráta ${inlineMath('75 %')}, od
          ${inlineMath('5°')} ztráta ${inlineMath('100 %')}.`,
        `<b>Maximální chyba</b> · Pod ${inlineMath('2°')} ztráta ${inlineMath('0 %')}, od ${inlineMath('2°')}
          do méně než ${inlineMath('5°')} ztráta ${inlineMath('25 %')}, od ${inlineMath('5°')} do méně než
          ${inlineMath('10°')} ztráta ${inlineMath('50 %')}, od ${inlineMath('10°')} ztráta
          ${inlineMath('100 %')}.`,
      ],
      'Ztráty bodů za jeden běh',
    ),
  ],
];

const kids = [
  [
    'Exercise 3',
    'Keep your <em>eyes on the ball</em>',
    [
      paragraph(
        '<b>Gaze</b> means where you are looking. In Exercise 3, iCub turns its head to keep looking at a rolling ' +
          'ball.',
      ),
      prompt('Play the clip. Watch the blue line. Where does it point when iCub is looking at the ball?'),
    ],
    clipEn,
  ],
  [
    'Looking together',
    'Can you point with your eyes?',
    [
      paragraph(
        'Your eyes can give a friend a clue. When your friend follows your gaze, you can both look at the ' +
          'same thing.',
      ),
      paragraph('When a robot talks with you and looks at your face, it can seem a little more like a person.'),
      prompt(
        'Pick something in the room and look at it. Keep your hands still and say nothing. Can your friend ' +
          'guess what you picked? Then swap roles.',
      ),
    ],
    sharedAttentionEn,
  ],
  [
    'Where iCub looks',
    'Why turn your head?',
    [
      paragraph(
        'Hold up a finger and watch it. Move it slowly to the side and turn your head to follow it. iCub can ' +
          'turn its head to keep a moving ball in its camera picture too.',
      ),
      question(
        'Why look at the ball before reaching for it?',
        'The camera helps iCub find where the ball is. Then iCub can aim its hand there.',
      ),
    ],
    photo(
      'assets/eye-view-green.png',
      'Green ball on the table seen by iCub’s left eye',
      'iCub’s left-eye view · Green ball on the table',
    ),
  ],
  [
    'Camera view',
    'Bring the ball back into view',
    [
      paragraph('The blue patch shows how much the camera can see. The little window shows what the camera sees.'),
      prompt(
        'Move the <b>Ball</b> until it disappears from the window. Press <b>Correct gaze</b> one click at a ' +
          'time. When does the ball come back? Can you bring it to the middle?',
      ),
    ],
    cameraLab,
  ],
  [
    'Two directions',
    'Aim at the ball',
    [
      paragraph(
        `The blue line shows where iCub is looking. The red line leads to the ball. The angle between them
          tells you how far to turn. A reading of ${inlineMath('0°')} means the two lines point the same way.`,
      ),
      prompt(
        'Take turns with a partner. One moves the <b>Ball</b> slider to three different spots. The other ' +
          'turns the <b>Head</b> to line up the two rays each time. Which move takes the biggest turn?',
      ),
    ],
    lab,
  ],
  [
    'Studio challenge',
    'Can iCub find the ball?',
    [
      paragraph('In pyCub Studio, pick a mode and set <b>World</b> to <b>Table with a ball</b>.'),
      practiceModes([
        ['Kid GUI (Buttons)', 'Click <b>Shuffle Ball</b>. Aim at the ball with the <b>Head</b> buttons.'],
        [
          'Kid “Scratch” (Blocks)',
          'Use <b>shuffle ball</b> in <b>Robot Actions</b>. Find the horizontal and vertical angles in ' +
            '<b>Sensors</b>.',
        ],
        [
          'Kid Programming (Python)',
          'Call <code>randomize_ball()</code>. Find both angle readings in the palette under <b>Sensors &amp; ' +
            'Loops</b>.',
        ],
      ]),
      prompt(
        `Can you line up iCub’s gaze twice in a row? If you’re coding, get both angles close to ${inlineMath('0°')}.`,
      ),
    ],
    photo(
      'assets/simulator-challenge.png',
      'iCub looks down at a red ball near the far edge of the table',
      'Table with a ball · iCub has turned to look at the new spot.',
    ),
  ],
];

const kidsCs = [
  [
    'Cvičení 3',
    'Nespusť <em>míček z očí</em>',
    [
      paragraph(
        '<b>Směr pohledu</b> říká, kam se díváš. Ve cvičení 3 iCub otáčí hlavou a sleduje kutálející se míček.',
      ),
      prompt('Pusť si ukázku a sleduj modrou čáru. Kam míří, když se iCub dívá na míček?'),
    ],
    clipCs,
  ],
  [
    'Společný pohled',
    'Umíš ukázat očima?',
    [
      paragraph(
        'Pohledem můžeš kamarádovi něco ukázat. Když se podívá tam, kam se díváš ty, všímáte si oba stejné ' +
          'věci.',
      ),
      paragraph('Když si s tebou robot povídá a dívá se ti přitom do tváře, může působit víc jako člověk.'),
      prompt(
        'Vyber si věc v místnosti a podívej se na ni. Nemluv ani neukazuj prstem. Uhodne kamarád, co sis ' +
          'vybral? Pak se vystřídejte.',
      ),
    ],
    sharedAttentionCs,
  ],
  [
    'Kam se iCub dívá',
    'Proč otáčet hlavou?',
    [
      paragraph(
        'Zvedni prst a dívej se na něj. Pomalu ho posuň do strany a otoč za ním hlavu. I iCub může otáčet ' +
          'hlavou, aby mu míček nezmizel z obrazu kamery.',
      ),
      question(
        'Proč se podívat na míček, než pro něj sáhneš?',
        'Kamera iCubovi pomůže zjistit, kde míček je. Pak k němu iCub může nasměrovat ruku.',
      ),
    ],
    photo(
      'assets/eye-view-green.png',
      'Zelený míček na stole z pohledu levého oka robota',
      'Pohled z levého oka iCuba · Zelený míček na stole',
    ),
  ],
  [
    'Obraz kamery',
    'Vrať míček do záběru',
    [
      paragraph('Modrá plocha ukazuje, kam až kamera dohlédne. V malém okně vidíš její obraz.'),
      prompt(
        'Posuň <b>Míček</b>, až v okně zmizí. Stiskni <b>Opravit pohled</b> a sleduj, co se stane po každém ' +
          'kliknutí. Kdy se míček vrátí do záběru? Dostaneš ho doprostřed?',
      ),
    ],
    cameraLab,
  ],
  [
    'Dva směry',
    'Zamiř na míček',
    [
      paragraph(
        `Modrá čára ukazuje, kam se iCub dívá. Červená míří k míčku. Úhel mezi nimi říká, o kolik má iCub
          otočit hlavu. Hodnota ${inlineMath('0°')} znamená, že obě čáry míří stejným směrem.`,
      ),
      prompt(
        'Střídejte se ve dvojici. Jeden posune <b>Míček</b> postupně na tři různá místa. Druhý pokaždé otočí ' +
          '<b>Hlavu</b> tak, aby obě čáry mířily stejným směrem. Kdy musíš hlavu otočit nejvíc?',
      ),
    ],
    lab,
  ],
  [
    'Úkol ve Studiu',
    'Najde iCub míček?',
    [
      paragraph('V pyCub Studiu zvol režim a v nabídce <b>Svět</b> vyber <b>Stůl s míčkem</b>.'),
      practiceModes([
        [
          'Dětské ovládání (Tlačítka)',
          'Klikni na <b>Přemístit míček</b>. Tlačítky v panelu <b>Hlava</b> zamiř na míček.',
        ],
        [
          'Dětské „Scratch“ (Bloky)',
          'V části <b>Hotové pohyby</b> použij blok <b>přemístit míček</b>. Vodorovný a svislý úhel najdeš v ' +
            'části <b>Senzory</b>.',
        ],
        [
          'Dětské programování (Python)',
          'Použij <code>přemísti_míček()</code>. Oba úhly najdeš v paletě příkazů v části <b>Senzory a ' +
            'cykly</b>.',
        ],
      ]),
      prompt(
        `Dokážeš na míček zamířit dvakrát za sebou? Při programování zkus oba úhly dostat co nejblíž k
          ${inlineMath('0°')}.`,
      ),
    ],
    photo(
      'assets/simulator-challenge.png',
      'iCub se dívá na červený míček u vzdáleného okraje stolu',
      'Stůl s míčkem · iCub se otočil za míčkem na nové místo.',
    ),
  ],
];
buildDeck(import.meta.url, {
  number: 3,
  title: { en: 'Gaze Control', cs: 'Řízení pohledu' },
  stylesheet: 'gaze.css',
  en: { university, kids: kids },
  cs: { university: universityCs, kids: kidsCs },
});
