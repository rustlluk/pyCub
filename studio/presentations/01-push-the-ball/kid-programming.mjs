export function kidProgramming(cs, screenshot) {
  const lang = cs ? 'cs' : 'en';
  const scratch = screenshot('scratch-' + lang,
    cs ? 'Otevřená nabídka Hotové pohyby v blokovém editoru.' : 'The Robot Actions toolbox open in the block editor.',
    cs ? 'Studio · Nabídka Hotové pohyby' : 'Studio · Robot Actions toolbox');
  const transfer = screenshot('scratch-python-' + lang,
    cs ? 'Tlačítko pro otevření vlastních bloků v dětském Pythonu.' : 'Button for opening your own blocks in Kid Programming.',
    cs ? 'Studio · Tlačítko pro otevření bloků v Pythonu' : 'Studio · Button for opening blocks as Python');
  const template = screenshot('kid-python-' + lang,
    cs ? 'Vedle tlačítek Spustit program a Zastavit je vybraná šablona s míčkem.'
       : 'The built-in ball example selected beside Run Program and Stop.',
    cs ? 'Studio · Vybraný pokus Zamávat a strčit do míčku' : 'Studio · Wave &amp; Push the Ball example selected');
  if (cs) return [
    [
      'Scratch · Bloky',
      'Vymysli robotí pozdrav',
      [
        '<p>V pyCub Studiu otevři <b>Dětské „Scratch“ (Bloky)</b>. Jak by tě mohl robot pozdravit? Nejdřív mu předveď svůj nápad.</p>',
        '<p>Prozkoumej nabídku <b>Hotové pohyby</b>. Vyber si pohyb, přetáhni ho na plochu a připoj ho k úvodním blokům. Stiskni <b>Spustit program</b>.</p>',
        '<aside>Dokážeš změnit pozdrav tak, aby spolužák poznal, který pohyb jsi přidal?</aside>',
        '<p>Pak zkus robotí „kopnutí“ rukou. Vyber svět <b>Stůl s míčkem</b> a pomocí bloků z nabídek <b>Ruce</b> a <b>Hlava a tělo</b> zkus míček odstrčit.</p>',
      ],
      scratch,
    ],
    [
      'Dětské API · Python',
      'Poznáš svůj pohyb v Pythonu?',
      [
        '<p>Ve Studiu nech na ploše svůj pozdrav. Stiskni <b>Otevřít jako Python v Dětském programování</b>. Studio ti ukáže, jak se tvoje bloky zapíšou jako příkazy.</p>',
        '<p>Najdi řádek pro pohyb, který jsi přidal. Vyber si jednu věc, kterou chceš změnit, třeba ruku, která mává. Uprav ji a stiskni <b>Spustit program</b>.</p>',
        '<aside>Před spuštěním ukaž, co podle tebe robot udělá. Trefil ses?</aside>',
      ],
      transfer,
    ],
    [
      'Dětské API · Míček',
      'Zkus odstrčit míček ve Studiu',
      [
        '<p>V <b>Dětském programování (Python)</b> vyber svět <b>Stůl s míčkem</b>. V nabídce vedle tlačítka Zastavit najdi připravený pokus <b>Zamávat a strčit do míčku</b>.</p>',
        '<p>Stiskni <b>Spustit program</b>. Sleduj pravou ruku. Pak v okně <b>Výstup a zprávy</b> zjisti, kolik zásahů robot zaznamenal.</p>',
        '<aside>Chceš zkusit jiný pohyb lokte? Restartuj svět, změň velikost jednoho pohybu a porovnej oba pokusy.</aside>',
      ],
      template,
    ],
  ];
  return [
    [
      'Scratch · Blocks',
      'Invent a robot greeting',
      [
        '<p>Open <b>Kid “Scratch” (Blocks)</b> in pyCub Studio. How could the robot say hello? Act out your idea first.</p>',
        '<p>Explore <b>Robot Actions</b>. Pick a move, drag it onto the workspace and snap it onto the starter blocks. Press <b>Run Program</b>.</p>',
        '<aside>Can you change the greeting so a friend can spot the move you added?</aside>',
        '<p>Then try a robot “kick” with its hand. Choose <b>Table with a ball</b> and use blocks from <b>Arms</b> and <b>Head &amp; Body</b> to knock the ball away.</p>',
      ],
      scratch,
    ],
    [
      'Kid API · Python',
      'Can you spot your move in Python?',
      [
        '<p>Keep your greeting on the Studio workspace. Press <b>Open as Python in Kid Programming</b>. Studio shows how your blocks look as written commands.</p>',
        '<p>Find the line for the move you added. Pick one thing to change, such as which hand waves. Make your change and press <b>Run Program</b>.</p>',
        '<aside>Before you run it, act out your prediction. Did the robot do what you expected?</aside>',
      ],
      transfer,
    ],
    [
      'Kid API · Ball',
      'Try pushing the ball in Studio',
      [
        '<p>In <b>Kid Programming (Python)</b>, choose the <b>Table with a ball</b> world. Open the menu beside Stop and select the built-in <b>Wave &amp; Push the Ball</b> example.</p>',
        '<p>Press <b>Run Program</b>. Watch the right hand, then check <b>Output &amp; Messages</b>. How many hits did the robot record?</p>',
        '<aside>Could a different elbow movement change the result? Restart the world, change the size of one move and compare your two runs.</aside>',
      ],
      template,
    ],
  ];
}
