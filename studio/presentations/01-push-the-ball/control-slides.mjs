// Studio practice immediately before the ball-pushing exercise.
import { inlineMath, pythonBlock, question } from '../build-deck.mjs';

const positionCode = `joint = "r_elbow"
start = client.get_joint_state(joint)[0]
target = start + 0.25

client.move_position(joint, target, velocity=0.5)
actual = client.get_joint_state(joint)[0]
print(target - actual)`;

const velocityCode = `engine = client.getPhysicsEngineParameters()
dt = engine["fixedTimeStep"]
steps_per_second = 1 / dt
duration = 0.5
steps = round(duration * steps_per_second)

joint = "r_elbow"
start = client.get_joint_state(joint)[0]
client.move_velocity(joint, 0.5)
try:
    for _ in range(steps):
        client.update_simulation(None)
finally:
    client.move_velocity(joint, 0)

end = client.get_joint_state(joint)[0]
print("Steps/s:", steps_per_second)
print("Simulated time (s):", steps * dt)
print("Angle change (rad):", end - start)`;

function example(code, caption) {
  return `<figure class="photo snippet">
  ${pythonBlock(code)}
  <figcaption>${caption}</figcaption>
</figure>`;
}

export function studentControls(cs, photo) {
  const topic = cs ? 'Normální režim · Řízení kloubu' : 'Normal Mode · Joint control';
  const chart = photo(
    cs ? 'elbow-response-cs' : 'elbow-response-en',
    cs
      ? 'Tečkované čáry vyznačují průsečíky se změnou úhlu 0,20 rad. Oranžová křivka jí dosáhne za ' +
          '0,20 s, modrá za 0,80 s. Obě se ustálí na změně 0,25 rad.'
      : 'Dotted guides mark an angle change of 0.20 rad. The orange trace reaches it at 0.20 s and the ' +
          'blue trace at 0.80 s. Both settle at a change of 0.25 rad.',
    cs
      ? `Změna úhlu pravého lokte (rad) v čase simulace (s) · Rychlostní limity ${inlineMath('0,25')} a ${inlineMath('1 rad/s')}`
      : `Right elbow angle change (rad) over simulation time (s) · Speed limits
          of ${inlineMath('0.25')} and ${inlineMath('1 rad/s')}`,
  );
  if (cs)
    return [
      [
        topic,
        'Zadejte lokti cílový úhel',
        [
          '<p>V Normálním režimu nahraďte ukázkové pohyby ve funkci <code>main()</code> tímto kódem. ' +
            'Ponechte řádek, který vytváří <code>client</code>. Skript spustíte klávesou F5.</p>',
          `<p>Chceme ohnout loket ještě o ${inlineMath('0,25 rad')} (asi ${inlineMath('14°')}). Příkaz očekává
            absolutní úhel, proto přírůstek přičteme k naměřené poloze. Parametr <code>velocity</code> omezuje
            rychlost v ${inlineMath('rad/s')}.</p>`,
          question(
            'Co se vypíše, pokud loket dosáhne cíle?',
            'Rozdíl mezi <code>target</code> a <code>actual</code> bude blízko nule. Obě hodnoty ' +
              'jsou úhly v radiánech.',
          ),
        ],
        example(positionCode, 'Řízení polohy · Rozdíl mezi cílovým a naměřeným úhlem (rad)'),
      ],
      [
        topic,
        'Jak daleko se dostane za půl sekundy?',
        [
          `<p>Spusťte druhou ukázku ze stejné výchozí polohy. Tentokrát zadáte rychlost
            ${inlineMath('0,5 rad/s')}. O délce pohybu rozhodne doba, po kterou příkaz působí.</p>`,
          `<p><code>fixedTimeStep</code> udává, o kolik sekund simulace postoupí za jeden krok. Převrácená
            hodnota je počet kroků za sekundu. Vynásobte ho požadovanou dobou a zaokrouhlete na celé kroky. Ve
            světě cvičení je to 120 kroků za ${inlineMath('0,5 s')} při 240 krocích za sekundu.</p>`,
          `<p>Uplynulý čas simulace je počet kroků krát <code>dt</code>. Při přesném sledování rychlosti by
            změna úhlu byla ${inlineMath('0,5 rad/s × 0,5 s = 0,25 rad')}.</p>`,
          question(
            'Jak dopadl zkušební běh?',
            `Ve světě s míčkem jsme naměřili změnu přibližně ${inlineMath('−0,20 rad')}. V rychlostním režimu
              pyCub omezuje moment motoru. Při zatížení gravitací se tak skutečná rychlost může od požadované
              lišit i znaménkem.`,
          ),
        ],
        example(velocityCode, 'Řízení rychlosti · Kroky simulace za sekundu, uplynulý čas (s) a změna úhlu (rad)'),
      ],
      [
        topic,
        'Stejný cíl, dvě rychlosti',
        [
          `<p>Graf porovnává dva běhy s řízením polohy. V obou se má úhel lokte zvětšit o
            ${inlineMath('0,25 rad')}. Modrá křivka má rychlostní limit ${inlineMath('0,25 rad/s')}, oranžová
            ${inlineMath('1 rad/s')}.</p>`,
          `<p>Na svislé ose najděte ${inlineMath('0,20 rad')} a sledujte tečkovanou čáru ke dvěma bodům. Od
            každého bodu se po svislé tečkované čáře dostanete k času na vodorovné ose.</p>`,
          question(
            `Za jak dlouho dosáhne modrá a oranžová křivka změny o ${inlineMath('0,20 rad')}?`,
            `Oranžová za přibližně <b>${inlineMath('0,20 s')}</b>, modrá za <b>${inlineMath('0,80 s')}</b>.
              Obě se nakonec ustálí na stejné cílové změně ${inlineMath('0,25 rad')}.`,
          ),
        ],
        chart,
      ],
    ];
  return [
    [
      topic,
      'Give the elbow a target angle',
      [
        '<p>In Normal Mode, replace the example moves inside <code>main()</code> with this snippet. ' +
          'Keep the line that creates <code>client</code>. Press F5 to run.</p>',
        `<p>We want another ${inlineMath('0.25 rad')} of bend (about ${inlineMath('14°')}). The command takes
          an absolute angle, so add the increment to the measured starting position. The <code>velocity</code>
          argument caps the speed in ${inlineMath('rad/s')}.</p>`,
        question(
          'What should the console print if the elbow reaches its target?',
          'The difference between <code>target</code> and <code>actual</code> should be close to ' +
            'zero. Both angles are in radians.',
        ),
      ],
      example(positionCode, 'Position control · Difference between target and measured angle (rad)'),
    ],
    [
      topic,
      'How far in half a second?',
      [
        `<p>Run this second snippet from the same starting pose. This time the command asks for
          ${inlineMath('0.5 rad/s')}. How far the elbow turns depends on how long that command runs.</p>`,
        `<p><code>fixedTimeStep</code> is the number of simulated seconds per physics step. Take its
          reciprocal to get steps per second. Multiply by the desired duration and round to whole steps. In
          the exercise world, 240 steps per second gives 120 steps for ${inlineMath('0.5 s')}.</p>`,
        `<p>Elapsed simulation time is the step count times <code>dt</code>. With perfect velocity tracking,
          the turn would be ${inlineMath('0.5 rad/s × 0.5 s = 0.25 rad')}.</p>`,
        question(
          'What happened in a test run?',
          `The measured change was about ${inlineMath('−0.20 rad')}. pyCub limits motor effort in velocity
            mode. With gravity acting on the arm, the elbow turned opposite to the command.`,
        ),
      ],
      example(
        velocityCode,
        'Velocity control · Simulation steps per second, elapsed time (s) and angle change (rad)',
      ),
    ],
    [
      topic,
      'Same target, two speeds',
      [
        `<p>These two position-control runs both ask for ${inlineMath('0.25 rad')} of extra elbow bend. The
          blue run limits speed to ${inlineMath('0.25 rad/s')} and the orange run allows
          ${inlineMath('1 rad/s')}.</p>`,
        `<p>Start at ${inlineMath('0.20 rad')} on the vertical axis and follow the dotted line to the two
          dots. Follow each dotted guide down to read the time on the horizontal axis.</p>`,
        question(
          `When does each run reach an elbow angle change of ${inlineMath('0.20 rad')}?`,
          `The orange run reaches it at about <b>${inlineMath('0.20 s')}</b> and the blue run at
            <b>${inlineMath('0.80 s')}</b>. Both settle at the same target change of
            ${inlineMath('0.25 rad')}.`,
        ),
      ],
      chart,
    ],
  ];
}

export function kidControls(cs, photo, lab, studio) {
  const lang = cs ? 'cs' : 'en';
  const topic = cs ? 'Dětské ovládání · Tlačítka' : 'Kid GUI · Buttons';
  const arm = photo(
    'right-arm-' + lang,
    cs
      ? 'Tlačítka pravé ruky. V řádku Loket jsou tlačítka Ohnout a Natáhnout.'
      : 'Right arm panel. The Elbow row has Bend and Straighten buttons.',
    cs ? 'Dětské ovládání · Řádek Loket v panelu Pravá ruka' : 'Kid GUI · Elbow row in the Right arm panel',
  );
  const settings = photo(
    'step-speed-' + lang,
    cs ? 'Panel s nastaveným krokem 5° a rychlostí Pomalu.' : 'Step and speed panel with 5° and Slow selected.',
    cs
      ? `Dětské ovládání · Krok ${inlineMath('5°')} a rychlost Pomalu`
      : `Kid GUI · Step set to ${inlineMath('5°')} and speed set to Slow`,
  );
  if (cs)
    return [
      [
        topic,
        'Zastav ruku v kroužku',
        [
          '<p>Dostaň bílou tečku (ruku) do modrého kroužku. Tam má ruka čekat před odstrčením míčku.</p>',
          `<p><b>Krok</b> určuje, o kolik stupňů ${inlineMath('(°)')} se loket otočí po jednom stisknutí. Zvol
            krok ${inlineMath('15°')} a stiskni <b>Ohnout</b>. Zkus menší krok ${inlineMath('5°')}, když jsi
            blízko kroužku. Pokud ho přejedeš, zkus <b>Natáhnout</b>.</p>`,
          '<aside>Až se trefíš, ukaž, kde by měl ležet míček, aby ho další pohyb ruky zasáhl.</aside>',
        ],
        lab('jog'),
      ],
      [
        topic,
        'Vyzkoušej pyCub Studio',
        [
          '<p>Přepni se do Studia. Na úvodní obrazovce otevři <b>Dětské ovládání (Tlačítka)</b> a ' +
            'najdi tlačítka pro pohyb rukou.</p>',
        ],
        studio,
      ],
      [
        topic,
        'Které tlačítko ohne loket?',
        [
          '<p>Na panelu <b>Pravá ruka</b> najdi řádek <b>Loket</b>. Ve Studiu jednou stiskni ' +
            '<b>Ohnout</b> a sleduj, kam se pohne robotova dlaň.</p>',
          question(
            'Kterým tlačítkem pošleš ruku zase zpátky?',
            'Tlačítkem <b>Natáhnout</b>. Vyzkoušej ho a sleduj ruku.',
          ),
        ],
        arm,
      ],
      [
        topic,
        'Malý pohyb, nebo velký?',
        [
          '<p><b>Krok</b> říká, o kolik se kloub otočí po jednom stisknutí tlačítka. Značka ° ' +
            'znamená stupně. <b>Rychlost</b> říká, jak rychle se kloub otočí.</p>',
          question(
            `Při kterém kroku se ruka posune dál, při ${inlineMath('5°')} nebo ${inlineMath('15°')}?`,
            `Při kroku ${inlineMath('15°')}. Větší počet stupňů znamená větší otočení.`,
          ),
        ],
        settings,
      ],
    ];
  return [
    [
      topic,
      'Stop the hand in the ring',
      [
        '<p>Move the white dot (the hand) into the blue ring. That’s where you want the hand to wait ' +
          'before pushing the ball.</p>',
        `<p><b>Step</b> sets how many degrees ${inlineMath('(°)')} the elbow turns with each press. Choose
          ${inlineMath('15°')} and press <b>Bend</b>. Try the smaller ${inlineMath('5°')} step when you’re
          close to the ring. If you go past it, try <b>Straighten</b>.</p>`,
        '<aside>Once you land in the ring, point to where the ball would need to be for the next ' +
          'move to hit it.</aside>',
      ],
      lab('jog'),
    ],
    [
      topic,
      'Try pyCub Studio',
      ['<p>Switch to Studio. On the home screen, open <b>Kid GUI (Buttons)</b> and find the arm controls.</p>'],
      studio,
    ],
    [
      topic,
      'Which button bends the elbow?',
      [
        '<p>Find the <b>Elbow</b> row on the <b>Right arm</b> panel. In Studio, press <b>Bend</b> ' +
          'once and watch where the robot’s hand goes.</p>',
        question(
          'Which button sends the hand back the other way?',
          '<b>Straighten</b>. Try it and watch the hand.',
        ),
      ],
      arm,
    ],
    [
      topic,
      'A little bend or a big bend?',
      [
        '<p><b>Step</b> tells the joint how far to turn with one press of a button. The ° sign means ' +
          'degrees. <b>Speed</b> tells the joint how quickly to turn.</p>',
        question(
          `Which step will move the hand farther, ${inlineMath('5°')} or ${inlineMath('15°')}?`,
          `The ${inlineMath('15°')} step. More degrees means a bigger turn.`,
        ),
      ],
      settings,
    ],
  ];
}
