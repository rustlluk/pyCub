import { axis, buildDeck, definitions, equation, exerciseBrief, inlineMath, pythonBlock, question, steps } from '../build-deck.mjs';

const shared = '../01-push-the-ball';
const paragraph = text => `<p>${text}</p>`;
const prompt = text => `<aside>${text}</aside>`;
const lab = type => `<div class="lab" data-lab="${type}"></div>`;
const code = (source, caption) => `<figure class="photo snippet">
  ${pythonBlock(source)}
  <figcaption>${caption}</figcaption>
</figure>`;
const photo = (file, alt, caption) => `<figure class="photo">
  <img src="${shared}/assets/${file}.png" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
const clip = (label, caption, file) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/${file}.jpg" aria-label="${label}">
    <source src="assets/${file}.webm" type="video/webm">
    <source src="assets/${file}.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;

const exercise = '../../../exercises/exercise_2';
const slowClip = (file, label, caption) => clip(label, `½× playback · ${caption}`, file);
const slowClipCs = (file, label, caption) => clip(label, `Poloviční rychlost · ${caption}`, file);
const schedule = `for pose in waypoint_poses:
    client.move_cartesian(pose, wait=False)
    for _ in range(steps_per_target):
        client.update_simulation(None)

client.wait_motion_done()`;

const circleMath = equation(`<math display="block">
  <mi>p</mi><mo>(</mo><mi>θ</mi><mo>)</mo><mo>=</mo><mi>c</mi><mo>+</mo>
  <mi>R</mi><mo>(</mo><mi>cos</mi><mspace width=".16em"/><mi>θ</mi><mspace width=".16em"/><mi>u</mi><mo>+</mo>
  <mi>sin</mi><mspace width=".16em"/><mi>θ</mi><mspace width=".16em"/><mi>v</mi><mo>)</mo>
</math>
<math display="block">
  <mi>c</mi><mo>=</mo><msub><mi>p</mi><mn>0</mn></msub><mo>−</mo><mi>R</mi><mi>u</mi><mo>,</mo>
  <mspace width="1em"/>
  <mi>θ</mi><mo>=</mo><mn>2</mn><mi>π</mi><mi>s</mi>
</math>`);

const university = [
  [
    'Cartesian motion',
    'Plan the <em>hand’s path</em>',
    [
      paragraph(`Watch iCub move its right hand by +5 cm along the ${axis('x')}-axis and −5 cm along the ${axis('y')}-axis. The upper plot shows the hand’s path in Cartesian coordinates, which measure position along perpendicular axes. The lower plot shows how fast it moves at each moment.`),
      question('When is the hand moving fastest?', 'Near the middle of the move. The hand starts slowly, speeds up, then slows to a stop. A different trajectory could follow the same line with a different speed profile.'),
    ],
    slowClip('cartesian-line', 'iCub traces a diagonal with synchronized path and speed plots', `The upper plot shows planned (blue) and measured (orange) hand paths in the ${axis('xy')} plane (cm). The lower plot shows measured hand speed (cm/s) over simulation time (s).`),
  ],
  [
    'Cartesian path',
    'How do you draw a diagonal?',
    [
      paragraph(`The goal is +5 cm along ${axis('x')} and −5 cm along ${axis('y')}. One axis at a time gives an L. For a diagonal, take the same fraction <var>s</var> of each offset.`),
      equation('<var>p</var>(<var>s</var>) = <var>p</var><sub>0</sub> + <var>s</var> Δ<var>p</var>, &nbsp; 0 ≤ <var>s</var> ≤ 1'),
      paragraph('<var>p</var>(<var>s</var>) is the hand position at progress <var>s</var>. <var>p</var><sub>0</sub> is the start and Δ<var>p</var> is the full offset. The slider changes <var>s</var>, the fraction of the path covered. At 0 you are at the start, at 1 you are at the goal.'),
      question('What are the offsets halfway along the diagonal?', `At ${inlineMath('s = 0.5')}, the hand is +2.5 cm along ${axis('x')} and −2.5 cm along ${axis('y')} from the start.`),
    ],
    lab('line'),
  ],
  [
    'Simulator comparison',
    'The goal is only one point',
    [
      paragraph('Both runs aim for the same final pose in two simulated seconds. A sends one <code>move_cartesian</code> command with a lower joint-speed limit. B sends waypoints, intermediate targets along the straight line.'),
      question('Why does the hand rise in A?', 'A uses inverse kinematics once to find joint angles for the target pose. The joints move to their target angles, and their combined motion can curve the hand path. B supplies intermediate poses along the whole line.'),
    ],
    slowClip('endpoint-vs-waypoints', 'iCub compares a single Cartesian target with streamed straight-line waypoints', `Measured hand paths in the ${axis('yz')} plane (cm) for one target (orange) and streamed waypoints (blue). The dashed line is the planned path and the ring marks the target.`),
  ],
  [
    'Cartesian path',
    'Draw a circle in a plane',
    [
      paragraph(`Start with a centre <var>c</var> and radius <var>R</var>. In the ${axis('yz')} plane, the unit vectors <var>u</var> and <var>v</var> point along ${axis('y')} and ${axis('z')}. As progress <var>s</var> goes from 0 to 1, the angle <var>θ</var> makes one full turn.`),
      circleMath,
      definitions('en', [
        ["p(θ), p₀", "Hand position at angle θ and starting position, respectively."],
        ["u, v", "Perpendicular vectors of length 1 giving the two directions of the circle’s plane."],
        ["cos θ, sin θ", "Fractions of the radius in those directions. A full turn is 2π radians."],
      ]),
      question('Why move the centre away from the starting point?', 'The hand starts on the circle. Placing the centre one radius back along <var>u</var> makes <var>p</var>(0) equal to the starting position <var>p</var><sub>0</sub>.'),
    ],
    lab('circle'),
  ],
  [
    'Simulator example',
    'Trace a circle in the air',
    [
      paragraph('iCub follows a circle with a 3 cm radius and keeps its hand orientation fixed.'),
      question('What do the two dots show at the same time?', 'Blue is the requested position and orange is the measured one. A gap shows tracking error. When orange trails blue along the path, the hand is lagging.'),
    ],
    slowClip('cartesian-circle', 'iCub traces a circle in the yz plane', `Planned circle (blue) and measured hand path (orange) in the ${axis('yz')} plane. Coordinates are in centimetres from the starting point.`),
  ],
  [
    'Simulator comparison',
    'Too few points cut the circle',
    [
      paragraph('Both runs use a 3 cm radius and the same timing. A follows straight segments joining 4 points. B follows segments joining 24.'),
      question('Where does the four-point run cut in the most?', 'Near the middle of each chord, where the path is closest to the centre. The measured radius drops to about 2.1 cm with 4 points and 2.9 cm with 24.'),
    ],
    slowClip('circle-waypoints', 'Side-by-side simulator runs with four and twenty-four circle waypoints', `Measured hand paths in the ${axis('yz')} plane (cm) for 4 waypoints (orange) and 24 (blue). The dashed circle has a radius of 3 cm.`),
  ],
  [
    'Time law',
    'Give every waypoint a time',
    [
      paragraph('A trajectory assigns a time to each pose. The hand travels 5 cm in 2 s. Press <b>Play</b> to compare the two speed profiles.'),
      equation('τ = t/T, &nbsp; s(τ) = 10τ³ − 15τ⁴ + 6τ⁵'),
      definitions('en', [
        ["t, T", "Elapsed time and total move duration, both in seconds."],
        ["τ", "Fraction of time elapsed, from 0 to 1."],
        ["s(τ)", "Fraction of the path covered at that time. The highest power of τ is 5, so this is a quintic."],
      ]),
      question('Why are the dots closer together at the ends with quintic timing?', 'The dots are equally spaced in time. The quintic starts and ends at zero speed and acceleration, so the hand covers less distance per sample near the ends.'),
    ],
    lab('timing'),
  ],
  [
    'Setpoints',
    'Keep the hand moving between samples',
    [
      paragraph('<code>move_cartesian</code> solves inverse kinematics for one pose and sends joint setpoints.'),
      paragraph('With <code>wait=True</code>, pyCub steps the simulation while waiting for completion. Applying this to each waypoint can produce a stop-and-go motion.'),
      paragraph('With <code>wait=False</code>, send the next target on schedule and let the motors track it between updates. Check that the poses are reachable and that the joints can keep up.'),
    ],
    steps([
      `Sample the planned hand position ${inlineMath('p(t)')} at time ${inlineMath('t')}.`,
      'Convert the pose to joint targets with IK.',
      'Advance physics and measure the hand.',
      'Issue the next target on schedule.',
    ], 'One cycle of a waypoint stream'),
  ],
  [
    'Simulator comparison',
    'Stop at each point or pass through?',
    [
      paragraph('Both runs target the same line. A finishes each command and pauses at the intermediate points. B sends new targets while the hand is still moving.'),
      question('How do the stops show up in the speed plot?', 'A has three bursts separated by two dips to near zero. B has small speed fluctuations during one broad rise and fall. The hand keeps moving through the intermediate points.'),
    ],
    slowClip('waypoint-stops', 'Side-by-side simulator runs comparing waypoint stops with continuous target streaming', 'Measured hand speed (cm/s) over simulation time (s). Orange waits for each move to finish. Blue updates the target while moving.'),
  ],
  [
    'Simulation clock',
    'Give the robot time to move',
    [
      paragraph('Send a waypoint, then advance the simulation before sending the next one. Choose <code>steps_per_target</code> to match the time between your waypoints.'),
      question('What if you send all the waypoints before advancing the simulation?', 'Each command replaces the previous target. The robot starts moving with the final target already active.'),
    ],
    code(schedule, 'Sending waypoints and stepping the simulation'),
  ],
  [
    'Preemption',
    'Change the goal mid-motion',
    [
      paragraph('Preemption replaces the active motion before it finishes. Drop the unsent waypoints from the old plan and start issuing the new ones. The next <code>move_cartesian(..., wait=False)</code> call replaces the active setpoints.'),
      paragraph('At the switch, start the new plan at the current hand position. If the moving hand is still headed away from the new goal, matching its velocity means it first slows down and then turns.'),
      question('Which option keeps velocity continuous at 0.8 s?', '“Carry velocity” starts the replacement with the velocity of the old segment. “Restart from rest” jumps to zero velocity at the switch.'),
    ],
    lab('preemption'),
  ],
  [
    'Continuity',
    'How do you change goals smoothly?',
    [
      paragraph('Imagine the hand is moving right when a new goal arrives on the left. Start the new plan at the hand’s current position and carry its velocity into the new plan. The hand can then brake and turn back.'),
      paragraph('Estimate the current velocity from recent positions. A cubic can match position and velocity at both ends. A quintic can also match acceleration.'),
      question('Can the hand start braking harder without a jump in velocity?', 'Yes. Matching velocity keeps the speed and direction the same at the switch. Matching acceleration as well avoids a sudden change in how hard the hand is braking.'),
    ],
    steps([
      '<b><var>C⁰</var> · Position</b><br>Start the new plan at the same spot.',
      '<b><var>C¹</var> · Position and velocity</b><br>Keep the same speed and direction at the switch.',
      '<b><var>C²</var> · Position, velocity and acceleration</b><br>Keep the same rate of change of velocity too.',
    ], 'Each level carries more of the motion across the switch'),
  ],
  [
    'Simulator example',
    'Watch the hand reverse',
    [
      paragraph('At 0.80 s, the controller gets a new goal in the opposite direction. It drops the old targets and starts a cubic segment from the measured hand position and estimated velocity.'),
      question('Why does the hand keep going after the switch?', 'The replacement begins with the measured velocity. The hand slows before reversing. In the position plot, the turn is where the slope changes sign.'),
    ],
    slowClip('preemption', 'iCub reverses direction after a mid-motion goal change', `Hand displacement along ${axis('y')} from the start (cm) over simulation time (s). Blue shows the active plan, orange the measurement and dashed gray the discarded plan.`),
  ],
  [
    'Exercise 2 · Assignment',
    'Implement smooth lines and circles',
    [
      paragraph('Switch to pyCub Studio and open <b>Normal Mode (Full IDE &amp; .py)</b>. Choose <b>Examples &amp; Exercises → Course Exercises (1–5) → Exercise 2</b> to open <code>exercise_2.py</code>.'),
      paragraph('Implement <code>move(client, action, axis, r)</code> for smooth hand motion. Use the supplied client, keep the function and file names, and leave gravity on.'),
      paragraph('Return the start and end poses (<code>utils.Pose</code>) from <code>client.end_effector.get_position()</code>.'),
      paragraph(`${exerciseBrief(2)} · <a href="${exercise}/exercise_2.py">Starter file</a>`),
    ],
    steps([
      '<code>axis</code> and <code>r</code> are lists of equal length. Axis indices are 0 = x, 1 = y and 2 = z. Values in <code>r</code> are in metres.',
      '<code>"line"</code> · Apply signed offsets along one to three distinct axes at the same time. For a diagonal, try <code>axis=[0, 1], r=[0.05, -0.05]</code>.',
      '<code>"circle"</code> · Use one axis perpendicular to the plane and a positive radius. Try <code>axis=[0], r=[0.01]</code>.',
    ], 'Inputs to move()'),
  ],
  [
    'Exercise 2 · Assignment check',
    'Check the path and the speed',
    [
      paragraph('Select <b>Run Exercise Tester</b>. In <code>results.html</code>, compare the measured trace with the reference for each of the ten cases.'),
      paragraph('Each of the ten random cases earns one point if it meets all three geometric criteria. Write one implementation that works for all valid axis combinations.'),
      question('Can a line pass the geometry check and still feel jerky?', 'Yes. Plot the distance between successive measured positions divided by their time interval in cm/s. Dips near zero between bursts reveal unintended stops along a good line.'),
    ],
    steps([
      '<b>Line</b> · Path-length error &lt; 7.5 mm, direction error &lt; 0.1 rad and mean deviation from the line &lt; 1 cm.',
      '<b>Circle</b> · Check radius standard deviation &lt; 12.5% and mean radius error &lt; 10% of the requested radius. Mean plane deviation must be &lt; 0.1 m.',
      '<b>Smoothness</b> · Inspect speed across the whole motion, including the start and finish.',
    ], 'Tester criteria and a manual smoothness check'),
  ],
];

const universityCs = [
  [
    'Kartézský pohyb',
    'Naplánujte <em>dráhu ruky</em>',
    [
      paragraph(`Sledujte, jak iCub posune pravou ruku o +5 cm podél osy&nbsp;${axis('x')} a o −5 cm podél osy&nbsp;${axis('y')}. Horní graf ukazuje dráhu ruky v kartézských souřadnicích, které měří polohu podél navzájem kolmých os. Dolní graf ukazuje, jak rychle se v každém okamžiku pohybuje.`),
      question('Kdy se ruka pohybuje nejrychleji?', 'Přibližně uprostřed pohybu. Ruka se pomalu rozjede, zrychlí a pak zpomalí až do zastavení. Po stejné dráze může vést i trajektorie s jiným průběhem rychlosti.'),
    ],
    slowClipCs('cartesian-line', 'iCub vede ruku po úhlopříčce s grafy dráhy a rychlosti', `Nahoře je plánovaná (modrá) a naměřená (oranžová) dráha ruky v rovině&nbsp;${axis('xy')} (cm). Dole je naměřená rychlost ruky (cm/s) v čase simulace (s).`),
  ],
  [
    'Kartézská dráha',
    'Jak vést ruku po úhlopříčce?',
    [
      paragraph(`Cíl je o +5 cm podél osy&nbsp;${axis('x')} a o −5 cm podél osy&nbsp;${axis('y')} od startu. Pohyb po jedné ose a pak po druhé nakreslí L. Po úhlopříčce urazí ruka v obou osách stejný díl <var>s</var> posunu.`),
      equation('<var>p</var>(<var>s</var>) = <var>p</var><sub>0</sub> + <var>s</var> Δ<var>p</var>, &nbsp; 0 ≤ <var>s</var> ≤ 1'),
      paragraph('<var>p</var>(<var>s</var>) je poloha ruky po uražení dílu <var>s</var> dráhy. <var>p</var><sub>0</sub> je start a Δ<var>p</var> celý posun. Jezdec mění <var>s</var>, tedy projetou část dráhy. Při 0 je ruka na startu, při 1 v cíli.'),
      question('Jaké jsou posuny v polovině úhlopříčky?', `Pro ${inlineMath('s = 0,5')} je ruka o +2,5 cm podél osy&nbsp;${axis('x')} a o −2,5 cm podél osy&nbsp;${axis('y')} od startu.`),
    ],
    lab('line'),
  ],
  [
    'Srovnání v simulátoru',
    'Cíl je jen jeden bod',
    [
      paragraph('V obou ukázkách míří ruka do stejného cíle za dvě sekundy simulace. V A pošleme jeden příkaz <code>move_cartesian</code> a omezíme rychlost kloubů. V B zadáváme mezilehlé body na úsečce.'),
      question('Proč se ruka v A zvedne?', 'V A inverzní kinematika jednou vypočte úhly kloubů pro cílovou polohu a orientaci ruky. Klouby míří k cílovým úhlům a jejich společný pohyb může dráhu ruky zakřivit. V B zadáváme mezilehlé cíle po celé úsečce.'),
    ],
    slowClipCs('endpoint-vs-waypoints', 'iCub porovnává jeden kartézský cíl s průběžným zadáváním bodů úsečky', `Naměřené dráhy ruky v rovině&nbsp;${axis('yz')} (cm) pro jeden cíl (oranžově) a průběžně zadávané body (modře). Přerušovaná čára značí plánovanou dráhu, kroužek cíl.`),
  ],
  [
    'Kartézská dráha',
    'Kružnice leží v rovině',
    [
      paragraph(`Začněte středem <var>c</var> a poloměrem <var>R</var>. V rovině&nbsp;${axis('yz')} míří jednotkové vektory <var>u</var> a <var>v</var> podél os&nbsp;${axis('y')} a&nbsp;${axis('z')}. Když <var>s</var> roste od 0 do 1, úhel <var>θ</var> opíše jednu celou otáčku.`),
      circleMath,
      definitions('cs', [
        ["p(θ), p₀", "Poloha ruky pro úhel θ a výchozí poloha."],
        ["u, v", "Navzájem kolmé vektory délky 1, které udávají dva směry v rovině kružnice."],
        ["cos θ, sin θ", "Podíly poloměru v obou směrech. Celá otáčka má 2π radiánů."],
      ]),
      question('Proč je střed posunutý vůči výchozímu bodu?', 'Ruka začíná na obvodu. Posuneme-li střed o jeden poloměr proti směru <var>u</var>, vyjde <var>p</var>(0) právě ve výchozím bodě <var>p</var><sub>0</sub>.'),
    ],
    lab('circle'),
  ],
  [
    'Ukázka ze simulátoru',
    'Nakreslete kružnici ve vzduchu',
    [
      paragraph('iCub opisuje kružnici o poloměru 3 cm a zachovává orientaci ruky.'),
      question('Co ukazují obě tečky ve stejném čase?', 'Modrá označuje požadovanou polohu a oranžová změřenou. Jejich rozdíl ukazuje chybu sledování. Když je oranžová tečka na dráze za modrou, ruka se opožďuje.'),
    ],
    slowClipCs('cartesian-circle', 'iCub opisuje rukou kružnici v rovině yz', `Plánovaná kružnice (modře) a naměřená dráha ruky (oranžově) v rovině&nbsp;${axis('yz')}. Souřadnice jsou v centimetrech od výchozí polohy.`),
  ],
  [
    'Srovnání v simulátoru',
    'Příliš málo bodů zkrátí oblouk',
    [
      paragraph('Obě ukázky mají poloměr 3 cm a stejný časový průběh. V A spojujeme úsečkami 4 body, v B 24 bodů.'),
      question('Kde se dráha se čtyřmi body nejvíc přiblíží ke středu?', 'Zhruba uprostřed každé tětivy. Změřený poloměr klesne přibližně na 2,1 cm se 4 body a na 2,9 cm s 24 body.'),
    ],
    slowClipCs('circle-waypoints', 'Srovnání kruhových drah se čtyřmi a dvaceti čtyřmi body v simulátoru', `Naměřené dráhy ruky v rovině&nbsp;${axis('yz')} (cm) pro 4 body (oranžově) a 24 bodů (modře). Přerušovaná kružnice má poloměr 3 cm.`),
  ],
  [
    'Časový průběh',
    'Každý bod má svůj čas',
    [
      paragraph('Trajektorie přiřazuje každé poloze čas. Ruka urazí 5 cm za 2 s. Tlačítkem <b>Přehrát</b> porovnejte oba průběhy rychlosti.'),
      equation('τ = t/T, &nbsp; s(τ) = 10τ³ − 15τ⁴ + 6τ⁵'),
      definitions('cs', [
        ["t, T", "Uplynulý čas a celková doba pohybu, obojí v sekundách."],
        ["τ", "Uplynulý podíl času od 0 do 1."],
        ["s(τ)", "Část dráhy uražená v daném čase. Nejvyšší mocnina τ je 5, proto jde o polynom pátého stupně."],
      ]),
      question('Proč jsou při plynulém rozjezdu krajní tečky blíž u sebe?', 'Vzorky dělí stejný čas. U polynomu pátého stupně jsou na začátku i na konci rychlost a zrychlení nulové, takže tam ruka mezi vzorky urazí kratší vzdálenost.'),
    ],
    lab('timing'),
  ],
  [
    'Cílové hodnoty',
    'Ruka pokračuje přes mezilehlé body',
    [
      paragraph('<code>move_cartesian</code> řeší inverzní kinematiku pro jednu polohu a orientaci ruky a nastaví cíle kloubů.'),
      paragraph('S <code>wait=True</code> pyCub krokuje simulaci a čeká na dokončení pohybu. Pokud takto čekáte v každém bodě, může se ruka opakovaně zastavovat.'),
      paragraph('S <code>wait=False</code> zadávejte cíle v určených časech a mezi nimi nechte pracovat motory. Ověřte, že všechny cíle leží v dosahu a klouby stíhají pohyb.'),
    ],
    steps([
      `Odečtěte plánovanou polohu ruky ${inlineMath('p(t)')} v čase ${inlineMath('t')}.`,
      'Pomocí inverzní kinematiky určete cíle kloubů.',
      'Proveďte kroky simulace a změřte polohu ruky.',
      'V určeném čase zadejte další cíl.',
    ], 'Jeden průchod smyčkou pro odesílání bodů'),
  ],
  [
    'Srovnání v simulátoru',
    'Zastavit v bodě, nebo projet?',
    [
      paragraph('Obě ruce míří po stejné úsečce. V A se ruka v mezilehlých bodech zastaví. V B posíláme nové cíle ještě za pohybu.'),
      question('Jak poznáte zastávky z grafu rychlosti?', 'V A jsou tři špičky a mezi nimi dva propady téměř k nule. V B rychlost celkově vzroste a zase klesne. Mírně kolísá, ale ruka v mezilehlých bodech nezastaví.'),
    ],
    slowClipCs('waypoint-stops', 'Srovnání pohybu se zastávkami a plynulého průjezdu v simulátoru', 'Naměřená rychlost ruky (cm/s) v čase simulace (s). Oranžová ukázka čeká na dokončení každého pohybu. Modrá mění cíl za pohybu.'),
  ],
  [
    'Čas simulace',
    'Dejte robotovi čas na pohyb',
    [
      paragraph('Zadejte cíl a nechte simulaci postoupit, než zadáte další. Počet kroků <code>steps_per_target</code> zvolte podle času mezi cíli.'),
      question('Co se stane, když pošlete všechny cíle před prvním krokem simulace?', 'Každý příkaz přepíše předchozí cíl. Když se robot začne pohybovat, platí už poslední cíl.'),
    ],
    code(schedule, 'Zadávání cílů a krokování simulace'),
  ],
  [
    'Převzetí řízení (preempce)',
    'Změňte cíl za pohybu',
    [
      paragraph('Při preempci nahradíte právě vykonávaný pohyb před jeho dokončením. Zahoďte dosud neodeslané body původního plánu a začněte posílat nové. Další volání <code>move_cartesian(..., wait=False)</code> přepíše cíle kloubů.'),
      paragraph('Nový plán začněte v aktuální poloze ruky. Pokud se ruka ještě vzdaluje od nového cíle, při zachování rychlosti musí nejdřív zpomalit a potom se vrátit.'),
      question('U které volby zůstane rychlost při přepnutí v 0,8 s spojitá?', '„Navázat rychlostí“ použije počáteční rychlost z předchozího úseku. U volby „Začít z klidu“ rychlost skokem klesne na nulu.'),
    ],
    lab('preemption'),
  ],
  [
    'Spojitost',
    'Jak plynule změnit cíl?',
    [
      paragraph('Představte si, že ruka jede doprava a dostane nový cíl vlevo. Nový plán začne v aktuální poloze a se stejnou rychlostí. Ruka pak může zabrzdit a obrátit směr.'),
      paragraph('Rychlost odhadněte z posledních změřených poloh. Kubický polynom naváže polohu a rychlost na obou koncích. Polynom pátého stupně může navázat i zrychlení.'),
      question('Může ruka začít brzdit víc, aniž se rychlost změní skokem?', 'Ano. Při návaznosti rychlosti zůstane v okamžiku přepnutí stejný její směr i velikost. Návaznost zrychlení navíc brání skokové změně intenzity brzdění.'),
    ],
    steps([
      '<b><var>C⁰</var> · Poloha</b><br>Nový plán začíná na stejném místě.',
      '<b><var>C¹</var> · Poloha a rychlost</b><br>Při přepnutí zůstane stejný směr i velikost rychlosti.',
      '<b><var>C²</var> · Poloha, rychlost a zrychlení</b><br>Zůstane stejná i změna rychlosti za jednotku času.',
    ], 'Každá úroveň zachovává při přepnutí víc vlastností pohybu'),
  ],
  [
    'Ukázka ze simulátoru',
    'Sledujte, jak se ruka vrací',
    [
      paragraph('V čase 0,80 s dostane řízení nový cíl v opačném směru. Zruší zbývající body původního plánu a začne posílat body kubického úseku, který navazuje na změřenou polohu a odhadnutou rychlost ruky.'),
      question('Proč ruka po změně cíle ještě chvíli pokračuje původním směrem?', 'Nový úsek navazuje na změřenou rychlost. Ruka nejdřív zpomalí a pak se vrátí. V okamžiku obratu se sklon grafu polohy změní z klesajícího na rostoucí.'),
    ],
    slowClipCs('preemption', 'iCub po změně cíle za pohybu obrací směr', `Posun ruky od startu podél osy&nbsp;${axis('y')} (cm) v čase simulace (s). Modrá křivka ukazuje aktuální plán, oranžová měření a šedá přerušovaná zrušený plán.`),
  ],
  [
    'Cvičení 2 · Zadání',
    'Úsečky a kružnice',
    [
      paragraph('Přepněte do pyCub Studia a otevřete <b>Normální režim (Plné IDE &amp; .py)</b>. Volbou <b>Příklady &amp; Cvičení → Course Exercises (1–5) → Exercise 2</b> otevřete <code>exercise_2.py</code>.'),
      paragraph('Doplňte <code>move(client, action, axis, r)</code> pro plynulý pohyb ruky. Použijte předaný objekt <code>client</code>, zachovejte název funkce i souboru a nechte zapnutou gravitaci.'),
      paragraph('Z <code>client.end_effector.get_position()</code> získejte a vraťte počáteční a koncovou pózu typu <code>utils.Pose</code>.'),
      paragraph(`${exerciseBrief(2, 'cs')} · <a href="${exercise}/exercise_2.py">Šablona cvičení</a>`),
    ],
    steps([
      '<code>axis</code> a <code>r</code> jsou stejně dlouhé seznamy. Indexy os jsou 0 = x, 1 = y a 2 = z. Hodnoty v <code>r</code> jsou v metrech.',
      '<code>"line"</code> · Proveďte posuny v jedné až třech různých osách současně a se znaménkem. Zkuste šikmou úsečku s <code>axis=[0, 1], r=[0.05, -0.05]</code>.',
      '<code>"circle"</code> · Zadejte jednu osu kolmou k rovině a kladný poloměr. Zkuste <code>axis=[0], r=[0.01]</code>.',
    ], 'Vstupy funkce move()'),
  ],
  [
    'Cvičení 2 · Kontrola zadání',
    'Ověřte dráhu a rychlost',
    [
      paragraph('Klikněte na <b>Spustit tester cvičení</b>. V <code>results.html</code> porovnejte pro všech deset případů naměřenou a referenční dráhu.'),
      paragraph('Za každý z deseti náhodných případů získáte bod, pokud splníte všechna tři geometrická kritéria. Použijte jeden postup pro všechny povolené kombinace os.'),
      question('Může úsečka projít kontrolou tvaru a přesto působit trhaně?', 'Ano. Vzdálenost mezi dvěma po sobě změřenými polohami vydělte časem mezi nimi. V grafu rychlosti v cm/s se nechtěné zastávky projeví propady téměř k nule.'),
    ],
    steps([
      '<b>Úsečka</b> · Chyba délky dráhy &lt; 7,5 mm, odchylka směru &lt; 0,1 rad a průměrná odchylka od úsečky &lt; 1 cm.',
      '<b>Kružnice</b> · Směrodatná odchylka poloměru má být &lt; 12,5 % a chyba jeho průměru &lt; 10 % požadovaného poloměru. Průměrná odchylka od roviny má být &lt; 0,1 m.',
      '<b>Plynulost</b> · Podívejte se na rychlost během celého pohybu, včetně rozjezdu a dojezdu.',
    ], 'Kritéria testeru a vlastní kontrola plynulosti'),
  ],
];

const kids = [
  [
    'Exercise 2',
    'Draw with a <em>robot hand</em>',
    [
      paragraph('Imagine iCub is holding a pencil. What shape could it draw in the air?'),
      prompt('Play the clip and follow the moving hand with your finger.'),
      question('What did iCub draw?', 'A straight line. The orange trace shows where the hand went.'),
    ],
    slowClip('cartesian-line', 'iCub draws a straight line in the air', 'The orange line shows where the hand goes in the top graph and how fast it moves in the bottom graph.'),
  ],
  [
    'Straight or curved',
    'Can the hand stay on the line?',
    [
      paragraph('Both hands aim for the same spot. A gets only the finish point. B gets lots of little targets along the dotted line.'),
      question('Which hand stays closer to the dotted line?', 'B, the blue one. Its little targets guide it along the line. The orange hand moves up before coming back down.'),
    ],
    slowClip('endpoint-vs-waypoints', 'One iCub hand curves upward and the other follows a line', 'The dashed line is the planned path. The orange and blue lines show where the hands actually went.'),
  ],
  [
    'Line and circle',
    'Join the dots',
    [
      paragraph('Each small dot is a waypoint, a place for the hand to visit. Move the slider from start to finish and watch the blue dot follow the path.'),
      question('Try six dots, then twelve. Which looks rounder?', 'Twelve. The little straight pieces are shorter, so the shape looks closer to a circle.'),
    ],
    lab('shapes'),
  ],
  [
    'Round or pointy',
    'Can you spot the corners?',
    [
      paragraph('Watch iCub draw with four dots on the left and twenty-four on the right. Follow each hand with your finger.'),
      question('Which one looks more like a circle?', 'The blue one on the right. More dots give it smaller corners that are harder to see.'),
    ],
    slowClip('circle-waypoints', 'iCub draws a pointy shape with four dots and a rounder one with twenty-four', 'The dashed circles show what iCub is trying to draw.'),
  ],
  [
    'Speed',
    'Start gently and stop gently',
    [
      paragraph('Press <b>Play</b> and watch the moving dot. Choose <b>Ease in and out</b> and play again. Look at the first and last gaps between dots.'),
      prompt('Draw a line in the air. Start slowly, speed up halfway, then slow down as you reach the end.'),
      question('Where does the dot move slowly?', 'Near the start and the finish. There is only a small gap between the dots there.'),
    ],
    lab('timing'),
  ],
  [
    'Speed',
    'Do they move the same way?',
    [
      paragraph('Both hands head toward the same goal. Before you play, guess where each hand might slow down.'),
      prompt('Watch the hands once, then replay and compare the two lines in the graph. What difference do you notice?'),
      question('What changes between the orange and blue runs?', 'The orange hand pauses twice along the way. Those pauses are the low spots between the bumps. The blue hand keeps going. Try copying both moves with your hand.'),
    ],
    slowClip('waypoint-stops', 'Two iCub hands moving toward the same goal with their speeds plotted below', 'Higher bumps mean the hand is moving faster.'),
  ],
  [
    'New goal',
    'Change your mind halfway',
    [
      paragraph('The dot is heading right when it gets a new goal on the left. Choose “Carry velocity” and move the time slider past the switch.'),
      question('Which way does the dot move just after it gets the new goal?', 'It keeps going right for a moment, then turns left. Try it with your finger.'),
    ],
    lab('turn'),
  ],
  [
    'New goal',
    'Watch iCub turn back',
    [
      paragraph('iCub starts moving one way, then gets a new target in the other direction. Watch its hand as the blue line in the graph bends back.'),
      question('Does the hand turn around right away?', 'It keeps going a little farther first. Then it slows down, turns around, and moves toward the new target.'),
    ],
    slowClip('preemption', 'iCub slows down and turns the hand back toward a new target', 'The orange line shows the hand’s sideways movement from its starting point, in centimetres.'),
  ],
  [
    'Studio activity',
    'Try your own stop and go',
    [
      paragraph('Switch to <b>Kid Programming (Python)</b> in pyCub Studio. Replace the example moves with one 20° <code>bend_elbow</code>. Then select <b>Restart World</b> and try two 10° bends with a short <code>wait</code> between them.'),
      prompt('Predict where the hand will end up. Press <b>Run Program</b> for each trial. Does the hand draw a line or an arc?'),
      paragraph('The Kid API turns joints. To do the full Exercise 2 challenge with exact hand paths and the tester, open <b>Normal Mode</b>.'),
    ],
    photo('kid-python-en', 'The Run Program and Stop buttons in Kid Programming', 'pyCub Studio · Kid Programming'),
  ],
  [
    'Exercise 2 · Your challenge',
    'Draw a line and a circle',
    [
      paragraph('Pick <b>Line</b>, move <b>Progress</b> back to the start, and press <b>Play</b>. Then pick <b>Circle</b> and play it too.'),
      prompt('Try the circle with few dots and then with more. Which looks rounder? Trace both shapes with your hand, starting gently and slowing down at the end.'),
      paragraph('In the full Studio exercise, a Python program makes iCub’s hand follow both shapes. Here you plan the route and practise how the hand should move.'),
    ],
    lab('shapes'),
  ],
];

const kidsCs = [
  [
    'Cvičení 2',
    'Kresli <em>robotí rukou</em>',
    [
      paragraph('Představ si, že iCub drží tužku. Jaký tvar by dokázal nakreslit do vzduchu?'),
      prompt('Pusť si ukázku a sleduj prstem pohyb robotovy ruky.'),
      question('Co iCub nakreslil?', 'Rovnou čáru. Oranžová stopa ukazuje, kudy ruka projela.'),
    ],
    slowClipCs('cartesian-line', 'iCub kreslí do vzduchu rovnou čáru', 'Oranžová čára nahoře ukazuje, kudy ruka jede. Dole ukazuje, jak rychle se hýbe.'),
  ],
  [
    'Rovně, nebo obloukem',
    'Udrží se ruka na čáře?',
    [
      paragraph('Obě ruce míří na stejné místo. Ruka v A dostane jen cíl. Ruka v B dostává spoustu malých cílů podél čárkované čáry.'),
      question('Která ruka se drží blíž čárkované čáry?', 'Modrá ruka v B. Malé cíle ji vedou po čáře. Oranžová ruka se nejdřív zvedne a potom klesne.'),
    ],
    slowClipCs('endpoint-vs-waypoints', 'Jedna ruka robota se zvedne obloukem a druhá jede rovně', 'Čárkovaná čára ukazuje plán. Oranžová a modrá čára ukazují, kudy ruce opravdu jely.'),
  ],
  [
    'Úsečka a kružnice',
    'Spoj tečky',
    [
      paragraph('Každá malá tečka je průjezdní bod, tedy místo, kudy má projít ruka. Táhni posuvník od začátku do konce a sleduj modrou tečku.'),
      question('Zkus šest teček a potom dvanáct. Který tvar je kulatější?', 'Ten s dvanácti tečkami. Krátké rovné kousky poskládají tvar podobnější kružnici.'),
    ],
    lab('shapes'),
  ],
  [
    'Kulaté, nebo hranaté',
    'Najdeš rohy?',
    [
      paragraph('Vlevo iCub kreslí podle čtyř teček, vpravo podle čtyřiadvaceti. Zkus prstem sledovat každou ruku.'),
      question('Který obrázek se víc podobá kružnici?', 'Modrý vpravo. Když je teček víc, rohy jsou menší a hůř je poznáš.'),
    ],
    slowClipCs('circle-waypoints', 'Se čtyřmi tečkami kreslí iCub hranatý tvar, se čtyřiadvaceti kulatější', 'Čárkované kružnice ukazují, co se iCub snaží nakreslit.'),
  ],
  [
    'Rychlost',
    'Pomalu se rozjeď i zastav',
    [
      paragraph('Stiskni <b>Přehrát</b> a sleduj pohyb tečky. Vyber <b>Plynulý rozjezd a zastavení</b> a přehraj pohyb znovu. Sleduj mezery mezi tečkami na začátku a na konci.'),
      prompt('Nakresli do vzduchu úsečku. Začni pomalu, uprostřed zrychli a před koncem zase zpomal.'),
      question('Kde se tečka pohybuje pomalu?', 'U startu a u cíle. Mezi tečkami je tam jen malá mezera.'),
    ],
    lab('timing'),
  ],
  [
    'Rychlost',
    'Pohybují se obě ruce stejně?',
    [
      paragraph('Obě ruce míří ke stejnému cíli. Než pustíš video, tipni si, kde každá ruka zpomalí.'),
      prompt('Poprvé sleduj ruce, podruhé porovnej obě čáry v grafu. Jaký rozdíl vidíš?'),
      question('Jak se liší oranžový a modrý pokus?', 'Oranžová ruka se cestou dvakrát zastaví. V grafu jsou to propady mezi kopečky. Modrá ruka mezitím pokračuje. Zkus oba pohyby napodobit rukou.'),
    ],
    slowClipCs('waypoint-stops', 'Dvě ruce robota míří ke stejnému cíli a dole je graf jejich rychlosti', 'Čím vyšší kopeček, tím rychleji se ruka pohybuje.'),
  ],
  [
    'Nový cíl',
    'Rozmysli si to za pohybu',
    [
      paragraph('Tečka míří doprava, ale dostane nový cíl vlevo. Vyber „Navázat rychlostí“ a posuň čas za okamžik přepnutí.'),
      question('Kam se tečka pohne hned po změně cíle?', 'Ještě chvilku jede doprava, pak se otočí doleva. Zkus to prstem.'),
    ],
    lab('turn'),
  ],
  [
    'Nový cíl',
    'Sleduj, jak se ruka vrací',
    [
      paragraph('iCub rozjede ruku jedním směrem a pak dostane cíl na opačné straně. Sleduj ruku, když se modrá čára v grafu ohne zpátky.'),
      question('Otočí se ruka hned?', 'Nejdřív se ještě kousek posune původním směrem. Pak zpomalí, otočí se a zamíří k novému cíli.'),
    ],
    slowClipCs('preemption', 'iCub zpomalí a otočí ruku k novému cíli', 'Oranžová čára ukazuje, o kolik centimetrů se ruka posunula do strany od výchozí polohy.'),
  ],
  [
    'Úkol ve Studiu',
    'Vyzkoušej pohyb se zastávkou',
    [
      paragraph('Přepni do <b>Dětského programování (Python)</b> v pyCub Studiu. Pohyby z ukázky nahraď jedním ohnutím o 20° příkazem <code>ohni_loket</code>. Pak zvol <b>Restartovat svět</b> a zkus dvě ohnutí o 10° s krátkým <code>počkej</code> mezi nimi.'),
      prompt('Tipni si, kde ruka skončí. U každého pokusu stiskni <b>Spustit program</b>. Kreslí ruka úsečku, nebo oblouk?'),
      paragraph('Dětské příkazy otáčejí klouby. Celé cvičení 2 s přesnou dráhou ruky a automatickým testem otevřeš v <b>Normálním režimu</b>.'),
    ],
    photo('kid-python-cs', 'Tlačítka Spustit program a Zastavit v Dětském programování', 'pyCub Studio · Dětské programování'),
  ],
  [
    'Cvičení 2 · Tvůj úkol',
    'Nakresli úsečku a kružnici',
    [
      paragraph('Vyber <b>Úsečka</b>, vrať <b>Průběh</b> na začátek a stiskni <b>Přehrát</b>. Pak vyber <b>Kružnice</b> a přehraj ji taky.'),
      prompt('Zkus kružnici s malým a pak s větším počtem teček. Která je kulatější? Nakresli oba tvary rukou ve vzduchu. Pomalu se rozjeď a na konci zpomal.'),
      paragraph('V celém cvičení ve Studiu vede ruku robota po obou drahách program v Pythonu. Tady si dráhu navrhneš a vyzkoušíš, jak se má ruka pohybovat.'),
    ],
    lab('shapes'),
  ],
];

buildDeck(import.meta.url, {
  number: 2,
  title: { en: 'Smooth Movements', cs: 'Plynulé pohyby' },
  stylesheet: 'trajectory.css',
  en: { university, kids: kids },
  cs: { university: universityCs, kids: kidsCs },
});
