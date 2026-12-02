import { axis, buildDeck, definitions, equation, exerciseBrief, inlineMath, question, steps } from '../build-deck.mjs';

const shared = '../01-push-the-ball';
const exercise = '../../../exercises/exercise_3';
const paragraph = text => `<p>${text}</p>`;
const prompt = text => `<aside>${text}</aside>`;
const lab = '<div class="lab" data-lab="aim"></div>';
const cameraLab = '<div class="lab" data-lab="camera"></div>';
const photo = (path, alt, caption) => `<figure class="photo">
  <img src="${path}" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
const clip = (label, caption) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-3.jpg" aria-label="${label}">
    <source src="assets/exercise-3.webm" type="video/webm">
    <source src="assets/exercise-3.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;

const clipEn = clip('iCub tracking a red ball on a table', 'Exercise 3 simulator · The blue line shows where iCub is looking. The red line shows the direction from its head to the ball.');
const clipCs = clip('iCub sleduje červený míček na stole', 'Simulátor cvičení 3 · Modrá čára ukazuje, kam se iCub dívá. Červená čára míří od hlavy k míčku.');

const university = [
  [
    'Exercise 3',
    'Gaze <em>control</em>',
    [
      paragraph('Gaze is the direction iCub is looking. In Exercise 3, a ball rolls on a table and iCub turns its neck to keep looking at it.'),
      question('How can you tell when iCub is looking right at the ball?', 'The blue line from the head and the red line to the ball point in the same direction.'),
    ],
    clipEn,
  ],
  [
    'Active vision',
    'Why keep looking at the ball?',
    [
      paragraph('A camera sees only a limited part of the scene. This model shows a 50° horizontal field of view, the angle between the left and right edges of what the camera can see. Each <b>Correct gaze</b> click removes about half the signed error using the target direction supplied by the simulator.'),
      question('Can a camera keep measuring the ball after it leaves the frame?', 'Once the ball leaves the frame, image-based tracking needs to find it again. In Exercise 3 the simulator supplies the target direction independently of the camera image.'),
    ],
    cameraLab,
  ],
  [
    'Current and desired directions',
    'Measure the gap between two rays',
    [
      paragraph(`Both inputs are vectors of length 1 in the simulator’s fixed coordinate frame. <code>head_direction</code> (<var>g</var>) is the head’s local ${axis('z')}-axis rotated into the world. <code>head_ball_direction</code> (<var>b</var>) points from the head to the ball.`),
      equation('θ = atan2(‖<b>g</b> × <b>b</b>‖, <b>g</b> · <b>b</b>)'),
      paragraph(`The cross-product norm gives ${inlineMath('sin θ')} and the dot product gives ${inlineMath('cos θ')}. Together they give the opening angle in radians.`),
      definitions('en', [
        ["g, b", "Unit vectors pointing along the gaze and from the head to the ball, respectively."],
        ["θ", "Unsigned angle between the rays, from 0 to π radians (180°)."],
        ["×, ‖…‖", "Cross product, then vector length. For these unit vectors the result is 0 for aligned rays and 1 for perpendicular rays."],
        ["·", "Dot product. It is positive for acute angles, zero at a right angle, and negative for obtuse angles."],
        ["atan2(y, x)", "Recovers the angle from its sine and cosine, using the sign of each."],
      ]),
      question('Set the ball to +20° and the head to +10°, then +30°. What stays the same?', 'The opening angle is 10° both times. The signed turn changes from +10° to −10°. The lab shows yaw from above.'),
    ],
    lab,
  ],
  [
    'Neck joints',
    'Decide which way to turn',
    [
      paragraph('An opening angle of 10° can mean the ball is on either side of the gaze ray. Use signed directional information to decide which way each joint should move.'),
      paragraph(`The ball rolls in the table plane (${axis('x')}, ${axis('y')}). Even at constant height its direction from the head changes in 3D. <code>neck_yaw</code> turns left or right, and <code>neck_pitch</code> changes how far down the head looks.`),
      paragraph(`Compare signed azimuth and elevation in a common frame. Wrap the azimuth difference to ${inlineMath('[−π, π]')} and check the joint signs with small test moves.`),
      definitions('en', [
        ['[−π, π]', 'From −180° to +180°. Add or subtract full turns to get the shortest signed azimuth change.'],
        ['hypot(x, y)', 'Horizontal length of the direction vector, √(x² + y²).'],
      ]),
    ],
    steps([
      '<b>Azimuth</b> · <code>atan2(y, x)</code> gives the heading of a ray’s horizontal projection.',
      '<b>Elevation</b> · <code>atan2(z, hypot(x, y))</code> gives its angle above or below horizontal.',
    ], 'Angles of a direction (x, y, z) in a frame with z up'),
  ],
  [
    'Feedback',
    'Measure, correct, repeat',
    [
      paragraph('The tester supplies the latest two vectors and calls <code>gaze(...)</code> after each new simulation step. A controller uses the current error to choose its next correction.'),
      paragraph('Start with a small correction proportional to the signed error. As the rays align, the correction shrinks. The next measurement tells you whether the move helped.'),
      paragraph('The tester advances the simulation. Send a non-blocking joint command so it can keep stepping and measuring while the head moves.'),
    ],
    steps([
      'Measure the head direction and the direction to the ball.',
      'Choose a signed neck correction and issue the command.',
      'Advance physics and measure the new error.',
    ], 'One pass through the Exercise 3 feedback loop'),
  ],
  [
    'Exercise 3 · Assignment',
    'Implement gaze()',
    [
      paragraph('Switch to pyCub Studio and open <b>Normal Mode (Full IDE &amp; .py)</b>. Choose <b>Examples &amp; Exercises → Course Exercises (1–5) → Exercise 3</b>.'),
      paragraph('Fill in <code>gaze(client, head_direction, head_ball_direction)</code> in <code>exercise_3.py</code>. Both vectors have unit length. The first is the current gaze and the second points from the head to the ball as it moves in x and y.'),
      paragraph('Use the supplied client, keep the function and file names, and leave gravity on. Control the neck with non-blocking commands, using <code>wait=False</code> for position moves or using velocity control. Leave all <code>update_simulation()</code> calls to the tester.'),
      paragraph(`${exerciseBrief(3)} · <a href="${exercise}/exercise_3.py">Starter file</a>`),
    ],
    photo(`${shared}/assets/studio.png`, 'pyCub Studio launcher with Normal Mode at lower left', 'pyCub Studio · Normal Mode at the lower left'),
  ],
  [
    'Exercise 3 · Assignment check',
    'Track a rolling ball',
    [
      paragraph('Select <b>Run Exercise Tester</b> and open <code>results.html</code>. Studio runs 3 trials and the standalone tester defaults to 10. Each trial lasts 10 seconds and starts at 1 point.'),
      paragraph('The tester measures angular error in degrees at each step. Add the penalties for the mean absolute error and the peak error. The minimum score per trial is 0.'),
      question('What can a repeating overshoot tell you?', 'The correction may be too strong. Reduce the gain and compare the peak error after the ball changes direction.'),
    ],
    steps([
      '<b>Mean absolute error</b> · Below 0.5° loses 0%, 0.5° to below 1° loses 50%, 1° to below 5° loses 75%, and 5° or more loses 100%.',
      '<b>Peak error</b> · Below 2° loses 0%, 2° to below 5° loses 25%, 5° to below 10° loses 50%, and 10° or more loses 100%.',
    ], 'Penalties per trial'),
  ],
];

const universityCs = [
  [
    'Cvičení 3',
    'Řízení <em>pohledu</em>',
    [
      paragraph('Směr pohledu říká, kam se iCub dívá. Ve cvičení 3 se po stole kutálí míček a iCub otáčí hlavou tak, aby jej sledoval.'),
      question('Jak poznáte, že se iCub dívá přímo na míček?', 'Modrá čára od hlavy a červená čára k míčku míří stejným směrem.'),
    ],
    clipCs,
  ],
  [
    'Aktivní vidění',
    'Proč sledovat míček pohledem?',
    [
      paragraph('Kamera vidí jen omezený výřez scény. Model ukazuje vodorovný zorný úhel 50°, tedy úhel mezi levým a pravým okrajem záběru kamery. Každé kliknutí na <b>Opravit pohled</b> zmenší odchylku asi na polovinu. Směr k míčku dodává simulátor.'),
      question('Může kamera dál měřit polohu míčku, když zmizí ze záběru?', 'Když míček opustí záběr, musí ho systém sledující obraz znovu najít. Ve cvičení 3 dostáváme směr k míčku ze simulátoru nezávisle na obraze kamery.'),
    ],
    cameraLab,
  ],
  [
    'Aktuální a cílový směr',
    'Změřte úhel mezi dvěma paprsky',
    [
      paragraph(`Oba vstupy jsou vektory délky 1 ve společné pevné soustavě simulátoru. <code>head_direction</code> (<var>g</var>) je lokální osa ${axis('z')} hlavy převedená do souřadnic světa. <code>head_ball_direction</code> (<var>b</var>) míří od hlavy k míčku.`),
      equation('θ = atan2(‖<b>g</b> × <b>b</b>‖, <b>g</b> · <b>b</b>)'),
      paragraph(`Velikost vektorového součinu dává ${inlineMath('sin θ')}, skalární součin dává ${inlineMath('cos θ')}. Z nich dostanete úhel v radiánech.`),
      definitions('cs', [
        ["g, b", "Jednotkové vektory ve směru pohledu a od hlavy k míčku."],
        ["θ", "Úhel mezi paprsky bez znaménka, od 0 do π radiánů (180°)."],
        ["×, ‖…‖", "Vektorový součin a pak délka výsledného vektoru. Pro souběžné směry je výsledek 0, pro kolmé 1."],
        ["·", "Skalární součin. Je kladný pro ostrý úhel, nulový pro pravý a záporný pro tupý."],
        ["atan2(y, x)", "Určí úhel ze sinu a kosinu s využitím obou znamének."],
      ]),
      question('Nastavte míček na +20° a hlavu na +10°, pak na +30°. Co se nezmění?', 'Úhel mezi paprsky je v obou případech 10°. Znaménko otočení se změní z +10° na −10°. Obrázek ukazuje otočení hlavy při pohledu shora.'),
    ],
    lab,
  ],
  [
    'Klouby krku',
    'Určete směr otočení',
    [
      paragraph('Při odchylce 10° může být míček na kterékoli straně od směru pohledu. K určení směru pohybu každého kloubu potřebujete také znaménko odchylky.'),
      paragraph(`Míček se kutálí po stole v rovině (${axis('x')}, ${axis('y')}). I při stejné výšce míčku se směr od hlavy k míčku mění v prostoru. <code>neck_yaw</code> otáčí hlavou do stran, <code>neck_pitch</code> mění její sklon.`),
      paragraph(`Porovnejte azimut a elevaci ve stejné soustavě. Rozdíl azimutů převeďte do intervalu ${inlineMath('[−π, π]')} a znaménka kloubů ověřte malými zkušebními pohyby.`),
      definitions('cs', [
        ['[−π, π]', 'Od −180° do +180°. Přičtením nebo odečtením celých otáček získáte nejkratší změnu azimutu se znaménkem.'],
        ['hypot(x, y)', 'Délka vodorovného průmětu směrového vektoru, √(x² + y²).'],
      ]),
    ],
    steps([
      '<b>Azimut</b> · <code>atan2(y, x)</code> udává směr průmětu paprsku do vodorovné roviny.',
      '<b>Elevace</b> · <code>atan2(z, hypot(x, y))</code> udává úhel paprsku nad nebo pod vodorovnou rovinou.',
    ], 'Úhly směru (x, y, z) v soustavě s osou z nahoru'),
  ],
  [
    'Zpětná vazba',
    'Změřte, opravte, opakujte',
    [
      paragraph('Po každém novém kroku simulace tester předá dva aktuální vektory funkci <code>gaze(...)</code>. Regulátor podle aktuální odchylky určí další korekci.'),
      paragraph('Začněte malou korekcí úměrnou odchylce se znaménkem. Jak se paprsky přibližují, korekce se zmenšuje. Další měření ukáže, zda pohyb pomohl.'),
      paragraph('Simulaci krokuje tester. Pošlete neblokující příkaz, aby mohl během pohybu hlavy dál krokovat a měřit.'),
    ],
    steps([
      'Změřte směr pohledu a směr k míčku.',
      'Určete korekci kloubů se znaménkem a pošlete příkaz.',
      'Proveďte krok simulace a změřte novou odchylku.',
    ], 'Jeden průchod smyčkou zpětné vazby ve cvičení 3'),
  ],
  [
    'Cvičení 3 · Zadání',
    'Doplňte funkci gaze()',
    [
      paragraph('Přepněte do pyCub Studia a otevřete <b>Normální režim (Plné IDE &amp; .py)</b>. Zvolte <b>Příklady &amp; Cvičení → Course Exercises (1–5) → Exercise 3</b>.'),
      paragraph('V souboru <code>exercise_3.py</code> doplňte <code>gaze(client, head_direction, head_ball_direction)</code>. Oba vektory mají jednotkovou délku. První popisuje aktuální směr pohledu, druhý míří z hlavy k míčku, který se pohybuje v osách x a y.'),
      paragraph('Použijte předaný objekt <code>client</code>, zachovejte název funkce i souboru a nechte zapnutou gravitaci. Krční klouby ovládejte neblokujícími povely pomocí <code>wait=False</code> u polohového řízení nebo použijte rychlostní řízení. Volání <code>update_simulation()</code> přenechte testeru.'),
      paragraph(`${exerciseBrief(3, 'cs')} · <a href="${exercise}/exercise_3.py">Šablona</a>`),
    ],
    photo(`${shared}/assets/studio-cs.png`, 'Úvodní obrazovka pyCub Studia, vlevo dole je Normální režim', 'pyCub Studio · Normální režim vlevo dole'),
  ],
  [
    'Cvičení 3 · Kontrola zadání',
    'Sledujte kutálející se míček',
    [
      paragraph('Klikněte na <b>Spustit tester cvičení</b> a otevřete <code>results.html</code>. Studio spustí 3 běhy, samostatný tester ve výchozím nastavení 10. Každý běh trvá 10 sekund a je za 1 bod.'),
      paragraph('Tester v každém kroku měří úhlovou chybu ve stupních. Sečtěte ztráty za průměrnou absolutní a maximální chybu. Výsledek za každý běh je nejméně 0 bodů.'),
      question('Co může znamenat opakované přestřelování cíle?', 'Korekce může být příliš silná. Snižte zesílení a porovnejte špičky chyby po změně směru pohybu míčku.'),
    ],
    steps([
      '<b>Průměrná absolutní chyba</b> · Pod 0,5° ztráta 0 %, od 0,5° do méně než 1° ztráta 50 %, od 1° do méně než 5° ztráta 75 %, od 5° ztráta 100 %.',
      '<b>Maximální chyba</b> · Pod 2° ztráta 0 %, od 2° do méně než 5° ztráta 25 %, od 5° do méně než 10° ztráta 50 %, od 10° ztráta 100 %.',
    ], 'Ztráty bodů za jeden běh'),
  ],
];

const kids = [
  [
    'Exercise 3',
    'Keep your <em>eyes on the ball</em>',
    [
      paragraph('Gaze means where you are looking. In Exercise 3, iCub turns its head to keep looking at a rolling ball.'),
      prompt('Play the clip. Watch the blue line. Where does it point when iCub is looking at the ball?'),
    ],
    clipEn,
  ],
  [
    'Where iCub looks',
    'Why turn your head?',
    [
      paragraph('Hold up a finger and watch it. Move it slowly to the side and turn your head to follow it. iCub can turn its head to keep a moving ball in its camera picture too.'),
      question('Why look at the ball before reaching for it?', 'The camera helps iCub find where the ball is. Then iCub can aim its hand there.'),
    ],
    photo('../05-grasping/assets/eye-view.jpg', 'Green ball seen by iCub’s left eye', 'View from iCub’s left eye · Green ball on the table'),
  ],
  [
    'Camera view',
    'Bring the ball back into view',
    [
      paragraph('The blue patch shows how much the camera can see. The little window shows what the camera sees.'),
      prompt('Move the <b>Ball</b> until it disappears from the window. Press <b>Correct gaze</b> one click at a time. When does the ball come back? Can you bring it to the middle?'),
    ],
    cameraLab,
  ],
  [
    'Two directions',
    'Aim at the ball',
    [
      paragraph('The blue line shows where iCub is looking. The red line leads to the ball. The angle between them tells you how far to turn. A reading of 0° means the two lines point the same way.'),
      prompt('Move the Ball slider. Now turn the Head until the blue line reaches the ball. Move the ball to the other side and do it again.'),
    ],
    lab,
  ],
  [
    'Studio activity',
    'Turn iCub’s head',
    [
      paragraph('Switch to pyCub Studio and open <b>Kid GUI (Buttons)</b>. Find the <b>Head</b> panel.'),
      prompt('Press <b>Left</b> in <b>Head left / right</b>. Then press <b>Down</b> in <b>Head up / down</b>. Watch the robot’s face. Which button helped it look toward the table?'),
    ],
    photo('assets/head-en.png', 'Head panel with Left, Right, Up and Down buttons', 'pyCub Studio · Head panel'),
  ],
  [
    'Exercise 3 · Your challenge',
    'Keep up with the ball',
    [
      paragraph('Take turns with a partner. One moves the <b>Ball</b> slider to three different spots. The other uses the <b>Head</b> slider to aim the blue line at the ball each time.'),
      prompt('Can you line up the two rays three times in a row? Try one small move, then a bigger one. Which takes more correction?'),
      paragraph('In Studio’s <b>Normal Mode</b>, the full assignment uses Python to keep following a rolling ball automatically. Here you decide how far to turn.'),
    ],
    lab,
  ],
];

const kidsCs = [
  [
    'Cvičení 3',
    'Nespusť <em>míček z očí</em>',
    [
      paragraph('Směr pohledu říká, kam se díváš. Ve cvičení 3 iCub otáčí hlavou a sleduje kutálející se míček.'),
      prompt('Pusť si ukázku a sleduj modrou čáru. Kam míří, když se iCub dívá na míček?'),
    ],
    clipCs,
  ],
  [
    'Kam se iCub dívá',
    'Proč otáčet hlavou?',
    [
      paragraph('Zvedni prst a dívej se na něj. Pomalu ho posuň do strany a otoč za ním hlavu. I iCub může otáčet hlavou, aby mu míček nezmizel z obrazu kamery.'),
      question('Proč se podívat na míček, než pro něj sáhneš?', 'Kamera iCubovi pomůže zjistit, kde míček je. Pak k němu iCub může nasměrovat ruku.'),
    ],
    photo('../05-grasping/assets/eye-view.jpg', 'Zelený míček z pohledu levého oka robota', 'Pohled z levého oka iCuba · Zelený míček na stole'),
  ],
  [
    'Obraz kamery',
    'Vrať míček do záběru',
    [
      paragraph('Modrá plocha ukazuje, kam až kamera dohlédne. V malém okně vidíš její obraz.'),
      prompt('Posuň <b>Míček</b>, až v okně zmizí. Stiskni <b>Opravit pohled</b> a sleduj, co se stane po každém kliknutí. Kdy se míček vrátí do záběru? Dostaneš ho doprostřed?'),
    ],
    cameraLab,
  ],
  [
    'Dva směry',
    'Zamiř na míček',
    [
      paragraph('Modrá čára ukazuje, kam se iCub dívá. Červená míří k míčku. Úhel mezi nimi říká, o kolik má iCub otočit hlavu. Hodnota 0° znamená, že obě čáry míří stejným směrem.'),
      prompt('Posuň Míček. Potom otáčej Hlavou, až modrá čára dosáhne k míčku. Přesuň míček na druhou stranu a zkus to znovu.'),
    ],
    lab,
  ],
  [
    'Úkol ve Studiu',
    'Otoč robotovi hlavu',
    [
      paragraph('Přepni do pyCub Studia a otevři <b>Dětské ovládání (Tlačítka)</b>. Najdi panel <b>Hlava</b>.'),
      prompt('V řádku <b>Hlava vlevo / vpravo</b> stiskni <b>Doleva</b>. Potom v řádku <b>Hlava nahoru / dolů</b> stiskni <b>Dolů</b>. Sleduj robotův obličej. Které tlačítko mu pomohlo podívat se na stůl?'),
    ],
    photo('assets/head-cs.png', 'Panel Hlava s tlačítky Doleva, Doprava, Nahoru a Dolů', 'pyCub Studio · Panel Hlava'),
  ],
  [
    'Cvičení 3 · Tvůj úkol',
    'Udrž míček v dohledu',
    [
      paragraph('Střídejte se ve dvojici. Jeden pomocí posuvníku <b>Míček</b> vybere tři různá místa. Druhý pokaždé použije posuvník <b>Hlava</b>, aby modrá čára mířila na míček.'),
      prompt('Dokážeš srovnat obě čáry třikrát za sebou? Zkus jeden malý a jeden větší posun. Kdy musíš hlavu otočit víc?'),
      paragraph('V <b>Normálním režimu</b> Studia sleduje v celém cvičení kutálející se míček automaticky program v Pythonu. Tady rozhoduješ o otočení ty.'),
    ],
    lab,
  ],
];
buildDeck(import.meta.url, {
  number: 3,
  title: { en: 'Gaze Control', cs: 'Řízení pohledu' },
  stylesheet: 'gaze.css',
  en: { university, kids: kids },
  cs: { university: universityCs, kids: kidsCs },
});
