// Studio practice immediately before the ball-pushing exercise.
import { inlineMath, question } from '../build-deck.mjs';

const positionCode = `joint = "r_elbow"
start = client.get_joint_state(joint)[0]
target = start + 0.25

client.move_position(joint, target, velocity=0.5)
actual = client.get_joint_state(joint)[0]
print(target - actual)`;

const velocityCode = `joint = "r_elbow"
start = client.get_joint_state(joint)[0]
client.move_velocity(joint, 0.5)
try:
    for _ in range(120):
        client.update_simulation(None)
finally:
    client.move_velocity(joint, 0)

print(client.get_joint_state(joint)[0] - start)`;

function example(code, caption) {
  return `<figure class="photo snippet">
  <pre><code>${code}</code></pre>
  <figcaption>${caption}</figcaption>
</figure>`;
}

export function studentControls(cs, photo) {
  const topic = cs ? 'Normální režim · Řízení kloubu' : 'Normal Mode · Joint control';
  const chart = photo(cs ? 'elbow-response-cs' : 'elbow-response-en',
    cs ? 'Při obou rychlostních limitech se úhel změní o 0,25 rad. S vyšším limitem dosáhne loket cíle dříve.'
       : 'Both elbow traces settle at a change of 0.25 rad. The trace with the higher speed limit arrives first.',
    cs ? 'Měření v pyCub · pravý loket · exercise_1.yaml' : 'Measured in pyCub · right elbow · exercise_1.yaml');
  if (cs) return [
    [
      topic,
      'Zadejte lokti cílový úhel',
      [
        '<p>V Normálním režimu nahraďte ukázkové pohyby ve funkci <code>main()</code> tímto kódem. Ponechte řádek, který vytváří <code>client</code>. Skript spustíte klávesou F5.</p>',
        '<p>Chceme ohnout loket ještě o 0,25 rad (asi 14°). Příkaz očekává absolutní úhel, proto přírůstek přičteme k naměřené poloze. Parametr <code>velocity</code> omezuje rychlost v rad/s.</p>',
        question('Co se vypíše, pokud loket dosáhne cíle?', 'Rozdíl mezi <code>target</code> a <code>actual</code> bude blízko nule. Obě hodnoty jsou úhly v radiánech.'),
      ],
      example(positionCode, 'Řízení polohy · výstupem je odchylka v radiánech'),
    ],
    [
      topic,
      'Jak daleko se dostane za půl sekundy?',
      [
        '<p>Spusťte druhou ukázku ze stejné výchozí polohy. Tentokrát zadáte rychlost 0,5 rad/s. O délce pohybu rozhodne doba, po kterou příkaz působí.</p>',
        `<p>Ve světě cvičení připadá na jednu sekundu 240 fyzikálních kroků. Po 120 krocích zadáme nulovou rychlost. Pokud kloub sleduje příkaz přesně, natočí se o ${inlineMath('0,5 rad/s × 0,5 s = 0,25 rad')}.</p>`,
        question('Jak dopadl zkušební běh?', 'Ve světě s míčkem jsme naměřili změnu přibližně −0,20 rad. V rychlostním režimu pyCub omezuje moment motoru. Při zatížení gravitací se tak skutečná rychlost může od požadované lišit i znaménkem.'),
      ],
      example(velocityCode, 'Řízení rychlosti · každý průchod smyčkou posune simulaci o jeden krok'),
    ],
    [
      topic,
      'Stejný cíl, dvě rychlosti',
      [
        '<p>Graf ukazuje dvě měření v simulátoru. V obou bězích dostal loket příkaz změnit úhel o 0,25 rad. Modrá křivka má limit 0,25 rad/s, oranžová 1 rad/s.</p>',
        '<p>Odečtěte čas, kdy každý pohyb dosáhl změny 0,20 rad.</p>',
        question('Jak graf ukazuje stejný cíl při dvou rychlostech?', 'Oranžová křivka dosáhne 0,20 rad dřív. Obě se ustálí na změně 0,25 rad. Při odstrčení míčku zkuste změnit jen rychlost a pak změřte vzdálenost míčku od stolu.'),
      ],
      chart,
    ],
  ];
  return [
    [
      topic,
      'Give the elbow a target angle',
      [
        '<p>In Normal Mode, replace the example moves inside <code>main()</code> with this snippet. Keep the line that creates <code>client</code>. Press F5 to run.</p>',
        '<p>We want another 0.25 rad of bend (about 14°). The command takes an absolute angle, so add the increment to the measured starting position. The <code>velocity</code> argument caps the speed in rad/s.</p>',
        question('What should the console print if the elbow reaches its target?', 'The difference between <code>target</code> and <code>actual</code> should be close to zero. Both angles are in radians.'),
      ],
      example(positionCode, 'Position control · the printed value is the error in radians'),
    ],
    [
      topic,
      'How far in half a second?',
      [
        '<p>Run this second snippet from the same starting pose. This time the command asks for 0.5 rad/s. How far the elbow turns depends on how long that command runs.</p>',
        `<p>The exercise world takes 240 physics steps per second. After 120 steps, command zero speed. With perfect tracking, the turn would be ${inlineMath('0.5 rad/s × 0.5 s = 0.25 rad')}.</p>`,
        question('What happened in a test run?', 'The measured change was about −0.20 rad. pyCub limits motor effort in velocity mode. With gravity acting on the arm, the elbow turned opposite to the command.'),
      ],
      example(velocityCode, 'Velocity control · each loop iteration advances one physics step'),
    ],
    [
      topic,
      'Same target, two speeds',
      [
        '<p>These are two simulator runs. Both ask for 0.25 rad of extra elbow bend. Blue limits the speed to 0.25 rad/s. Orange allows 1 rad/s.</p>',
        '<p>Read off the time each trace takes to reach 0.20 rad.</p>',
        question('How do the two traces show the same target?', 'Orange gets to 0.20 rad sooner. Both traces settle at 0.25 rad. For the ball push, try varying the speed limit and measure how far the ball goes.'),
      ],
      chart,
    ],
  ];
}

export function kidControls(cs, photo, lab) {
  const lang = cs ? 'cs' : 'en';
  const topic = cs ? 'Dětské ovládání · Tlačítka' : 'Kid GUI · Buttons';
  const arm = photo('right-arm-' + lang,
    cs ? 'Tlačítka pravé ruky. V řádku Loket jsou tlačítka Ohnout a Natáhnout.'
       : 'Right arm panel. The Elbow row has Bend and Straighten buttons.', topic);
  const settings = photo('step-speed-' + lang,
    cs ? 'Panel s nastaveným krokem 5° a rychlostí Pomalu.'
       : 'Step and speed panel with 5° and Slow selected.', topic);
  if (cs) return [
    [
      topic,
      'Které tlačítko ohne loket?',
      [
        '<p><b>Teď si to vyzkoušej v pyCub Studiu.</b> Přepni se z prezentace do Studia a na úvodní obrazovce otevři <b>Dětské ovládání (Tlačítka)</b>.</p>',
        '<p>Na panelu <b>Pravá ruka</b> najdi řádek <b>Loket</b>. Ve Studiu jednou stiskni <b>Ohnout</b> a sleduj, kam se pohne robotova dlaň.</p>',
        question('Kterým tlačítkem pošleš ruku zase zpátky?', 'Tlačítkem <b>Natáhnout</b>. Vyzkoušej ho a sleduj ruku.'),
      ],
      arm,
    ],
    [
      topic,
      'Malý pohyb, nebo velký?',
      [
        '<p>Nastav <b>Krok</b> na <b>5°</b> a rychlost na <b>Pomalu</b>. Stiskni Ohnout, počkej a vrať loket tlačítkem Natáhnout.</p>',
        '<p>Teď vyber <b>15°</b> a stiskni Ohnout ještě jednou. Značka ° znamená stupně. Větší počet stupňů znamená větší otočení.</p>',
        question('Kdy ruka urazila delší cestu?', 'Při kroku 15°. Krok říká, o kolik se kloub otočí, a rychlost říká, jak rychle se otočí.'),
      ],
      settings,
    ],
    [
      topic,
      'Zastav ruku v kroužku',
      [
        '<p>Vyzkoušej si ovládání tady na snímku. Bílá tečka je ruka a modrý kroužek je místo, kde má před odstrčením čekat.</p>',
        '<p>Vyber krok a stiskni <b>Ohnout</b>. Podívej se, kde ruka skončila. Pokud kroužek přejedeš, zkus <b>Natáhnout</b> nebo menší krok.</p>',
        '<aside>Až se trefíš, ukaž, kde by měl ležet míček, aby ho další pohyb ruky zasáhl.</aside>',
      ],
      lab('jog'),
    ],
  ];
  return [
    [
      topic,
      'Which button bends the elbow?',
      [
        '<p><b>Try it now in pyCub Studio.</b> Switch from the slides to Studio. On the home screen, open <b>Kid GUI (Buttons)</b>.</p>',
        '<p>Find the <b>Elbow</b> row on the <b>Right arm</b> panel. In Studio, press <b>Bend</b> once and watch where the robot’s hand goes.</p>',
        question('Which button sends the hand back the other way?', '<b>Straighten</b>. Try it and watch the hand.'),
      ],
      arm,
    ],
    [
      topic,
      'A little bend or a big bend?',
      [
        '<p>Set <b>Step</b> to <b>5°</b> and choose <b>Slow</b>. Press Bend, watch it finish, then press Straighten to go back.</p>',
        '<p>Now choose <b>15°</b> and press Bend once more. The ° sign means degrees. More degrees means a bigger turn.</p>',
        question('Which tap took the hand farther?', 'The 15° step. Step tells the joint how far to turn, and speed tells it how quickly to turn.'),
      ],
      settings,
    ],
    [
      topic,
      'Stop the hand in the ring',
      [
        '<p>Try the buttons here on the slide. The white dot is the hand. The blue ring is where you want it to wait before a push.</p>',
        '<p>Choose a step, then press <b>Bend</b>. Look where the hand lands. If it goes past the ring, try <b>Straighten</b> or a smaller step.</p>',
        '<aside>Once you land in the ring, point to where the ball would need to be for the next move to hit it.</aside>',
      ],
      lab('jog'),
    ],
  ];
}
