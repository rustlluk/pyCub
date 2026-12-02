import { buildDeck, definitions, equation as eq, exerciseBrief, inlineMath, question, steps as sequence } from '../build-deck.mjs';

const shared = '../01-push-the-ball';
const exercise = '../../../exercises/exercise_5';
const p = text => `<p>${text}</p>`;
const ask = text => `<aside>${text}</aside>`;
const lab = name => `<div class="lab" data-lab="${name}"></div>`;
const photo = (path, alt, caption) => `<figure class="photo">
  <img src="${path}" alt="${alt}">
  <figcaption>${caption}</figcaption>
</figure>`;
const clip = (label, caption) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-5.jpg" aria-label="${label}">
    <source src="assets/exercise-5.webm" type="video/webm">
    <source src="assets/exercise-5.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;
const clipEn = clip('iCub picks up a green ball from a table',
  'Exercise 5 simulator · The main view shows the right hand lifting the green ball. The small window shows what the left eye sees.');
const clipCs = clip('iCub zvedá zelený míček ze stolu',
  'Simulátor cvičení 5 · V hlavním záběru zvedá pravá ruka zelený míček. Malé okno ukazuje, co vidí levé oko.');
const eyeEn = photo('assets/eye-view.jpg', 'Green ball on the tan tabletop in the left-eye camera',
  'Left-eye camera image · Green ball against the tabletop');
const eyeCs = photo('assets/eye-view.jpg', 'Zelený míček na hnědé desce stolu v obraze levého oka',
  'Snímek z kamery v levém oku · Zelený míček na pozadí desky stolu');
const ferrari = '<a href="https://doi.org/10.1109/ROBOT.1992.219918">Ferrari &amp; Canny (1992)</a>';
const ciocarlie = '<a href="https://doi.org/10.1177/0278364909105606">Ciocarlie &amp; Allen (2009)</a>';
const closure = '<a href="https://modernrobotics.northwestern.edu/nu-gm-book-resource/12-2-3-force-closure/">Modern Robotics §12.2.3</a>';
const depthDoc = '<a href="https://www.open3d.org/docs/release/python_api/open3d.visualization.rendering.Scene.html#open3d.visualization.rendering.Scene.render_to_depth_image">Open3D</a>';

const university = [
  ['Exercise 5', 'Grasp the <em>ball</em>', [
    p('iCub must find a green ball using its eye camera, bring the right hand around it, then lift it clear of the table. The grasp has to keep holding once the table stops supporting the ball.'),
    ask('In the clip, identify the pregrasp, finger closure and lift. When does the ball leave the table?'),
  ], clipEn],
  ['Grasp planning', 'Choose where and how to hold', [
    p('A grasp combines a wrist pose, a finger posture and contacts on the object. A precision grip uses fingertips for control. A power grasp wraps the fingers around the object and may use the palm for support.'),
    p('For the 2.5 cm radius ball, choose a reachable pregrasp with room to open the fingers. Aim for contacts on different sides of the ball while keeping the hand clear of the table.'),
  ], sequence([
    '<b>Pregrasp</b> · Open the hand and align the wrist above the ball.',
    '<b>Approach and close</b> · Move down to a pose where several fingers can make contact.',
    '<b>Lift and hold</b> · Raise the ball and check that it stays in the hand.',
  ], 'Three stages of the Exercise 5 grasp')],
  ['Coulomb friction', 'Forces that keep a contact from slipping', [
    eq('‖<b>f</b><sub>t</sub>‖ ≤ μ f<sub>n</sub> &nbsp; · &nbsp; f<sub>n</sub> ≥ 0 &nbsp; · &nbsp; θ = arctan μ'),
    p(`The inward normal force ${inlineMath('<i>f</i><sub>n</sub>')} is a push. The tangential force ${inlineMath('<b>f</b><sub>t</sub>')} lies along the surface. The static friction coefficient ${inlineMath('μ')} sets the cone half-angle ${inlineMath('θ')}. A required contact force outside the cone cannot be supported without slip.`),
    definitions('en', [
      ["fₙ, fₜ", "Inward force magnitude and tangential force vector at the contact, in newtons. The bars ‖…‖ take the vector’s length."],
      ["μ, θ", "Unitless static friction coefficient and the angle from the normal to the cone’s edge. Arctan gives the angle whose tangent equals μ."],
      ["Friction cone", "Set of forces the finger can transmit without slipping. Greater squeeze allows more force along the surface."],
    ]),
    question(`Drag ${inlineMath('μ')} down with the squeeze fixed. What changes?`, `The friction cones narrow. Once the forces needed to support the object lie outside the cones, the grip slips.`),
  ], lab('friction')],
  ['Lift against gravity', 'Squeeze gives friction room to act', [
    eq('2 μ f<sub>n</sub> ≥ mg'),
    p(`In this static example, two opposite point contacts at the same height share the weight equally. Each needs an upward tangential force of ${inlineMath('<i>mg</i>/2')}. Their horizontal pushes cancel.`),
    p('Increasing the squeeze enlarges the available tangential force at that contact. In Exercise 5 a slow lift makes it easier to tell whether the ball is slipping or was pushed away during closure.'),
    definitions('en', [
      ["fₙ, μ", "Squeeze force per finger in newtons, and the static friction coefficient. Each finger can supply up to μfₙ of tangential force."],
      ["m, g, mg", "Mass in kilograms, gravitational acceleration (about 9.81 m/s²), and weight in newtons."],
    ]),
    question(`Set ${inlineMath('μ')} to 0.25. How much squeeze per finger holds a 0.10 kg object?`, `About 1.96 N per finger. Each contact supports half the weight, so the minimum normal force is ${inlineMath('mg/(2μ)')}.`),
  ], lab('friction')],
  ['Contact wrenches', 'Factor in the moment arm', [
    eq('<b>w</b><sub>i</sub> = (<b>f</b><sub>i</sub>, <b>r</b><sub>i</sub> × <b>f</b><sub>i</sub>)'),
    p('A wrench combines force (N) and torque (N·m). <b>r</b><sub>i</sub> runs from a chosen object origin to contact <i>i</i>. Use the same origin and axes for every wrench before adding them.'),
    definitions('en', [
      ["i, wᵢ", "Contact index and that contact’s combined force-and-torque vector."],
      ["fᵢ, rᵢ", "Contact force and offset to the contact from the chosen origin. The cross product rᵢ × fᵢ gives the torque about that origin."],
    ]),
    p('At static equilibrium the summed contact wrench balances the external wrench. A lift needs upward force to balance gravity and enough torque authority to handle off-centre contact and disturbances.'),
  ], sequence([
    'A radial push on the sphere passes through its centre and gives zero moment there.',
    'An upward force at a side contact makes a moment about the centre.',
    'Equal upward forces at diametrically opposite contacts support weight while cancelling their moments.',
  ], 'Moments about the object centre')],
  ['Grasp wrench space (GWS)', 'Combine what the contacts can exert', [
    p('The GWS is the set of net wrenches achievable under a chosen contact model and force budget. Approximate each 3D friction cone by edge rays, then map those forces into wrenches.'),
    p('With a shared budget on total normal force, normalize each edge to unit normal force and scale by the budget. The convex hull of those edge wrenches and zero gives the resulting polytope.'),
    definitions('en', [
      ["Fₓ, Fᵧ", "Net sideways and upward force, in newtons. This diagram fixes the sideways component at zero."],
      ["τ/R", "Twisting torque τ divided by the contact’s distance R from the centre. This puts both plot axes in newtons."],
      ["μ", "Static friction coefficient. Larger μ allows more sideways force at each contact for the same squeeze."],
      ["Convex hull", "Smallest convex region containing the listed points, including the zero-force case. It represents combinations of the available contact forces."],
    ]),
    ask(`This slice models two opposing contacts at distance ${inlineMath('R')} from the centre. Set twist to zero, then add twist and see how much upward force is still available.`),
  ], lab('wrench')],
  ['Grasp quality', 'What disturbances can it resist?', [
    p(`A grasp has force closure if it can resist forces and torques in every direction. Two hard point contacts cannot resist twisting around the line joining them. ${closure}`),
    p(`Ferrari–Canny ${inlineMath('ε')} measures the margin against the hardest disturbance to resist. The larger the sphere that fits around zero in wrench space, the larger the margin. ${ferrari}`),
    definitions('en', [
      ["Fₓ, Fᵧ", "Net sideways and upward force, in newtons. This diagram fixes the sideways component at zero."],
      ["τ/R", "Twisting torque τ divided by the contact’s distance R from the centre. This puts both plot axes in newtons."],
      ["μ", "Static friction coefficient. Larger μ allows more sideways force at each contact for the same squeeze."],
      ['ε in the full GWS', 'Radius of the largest sphere centred at zero in the full grasp wrench space. Use the same norm, force budget and torque scale across grasps. Force closure requires a positive radius.'],
    ]),
    ask('Raise force and torque until the point leaves the shaded region. The dashed circle shows the radius in this slice. A 3D grasp needs margin in all six wrench directions.'),
  ], lab('quality')],
  ['Eigengrasps', 'Coordinate many joints with a few numbers', [
    eq('<b>q</b> = <b>q</b><sub>0</sub> + E<b>a</b>'),
    p(`Each column of ${inlineMath('E')} describes one way to move the fingers together. A few coefficients ${inlineMath('a')} make planning easier and limit the reachable postures. ${ciocarlie}`),
    definitions('en', [
      ["q, q₀", "Finger joint angles for the chosen grasp and the reference posture."],
      ["E, a", "Matrix of posture directions (eigengrasps) and the coefficients giving how far to follow each direction."],
      ['PCA', 'Principal component analysis finds the main directions of variation across example postures. You can use those directions as the columns of E.'],
    ]),
    p('In Exercise 5, <code>move_fingers(closure)</code> moves ten joints between their limits using a single value from 0 to 1.'),
    ask('Change the common flex and then the outer-finger bias. How many different joint angles can two inputs control together?'),
  ], lab('posture')],
  ['Exercise 5 · RGB', 'Find the ball in the image', [
    p('Implement <code>Grasper.find_the_ball()</code>. The supplied configuration opens <code>l_eye</code>. Read <code>self.get_rgb()</code> and find a compact green region. Use tolerance for shading instead of requiring an exact RGB triple.'),
    p('Use the centre of the selected region. Return <code>(u, v)</code> in pixels, where <i>u</i> is the column and <i>v</i> is the row. For depth indexing, use <code>depth[v, u]</code> at valid integer pixel coordinates.'),
    question('Which pixels should determine the centre?', 'Use the connected green patch on the tabletop. Its centre gives the pixel to look up in the depth image.'),
  ], eyeEn],
  ['Exercise 5 · Depth', 'Recover a world point', [
    p(`In <code>Grasper.grasp(center)</code>, sample the matching <code>self.get_depth()</code> frame. Pass the original depth-buffer value <code>d</code> (0–1) and the pixel column and row <code>u, v</code> to <code>self.get_3d_point(u, v, d)</code> to unproject into world coordinates. ${depthDoc}`),
    p('The ray meets the visible surface before it reaches the centre. For a ray through the centre of the sphere, add one radius (0.025 m) along the unit direction from pupil to surface. This is an approximation when the image centre is off.'),
  ], sequence([
    '<b>Pixel</b> · <code>(u, v)</code> locates the viewing ray.',
    '<b>Depth</b> · <code>get_3d_point(u, v, d)</code> locates the visible surface on that ray.',
    '<b>Radius</b> · Move 0.025 m farther along the central ray to estimate the ball centre.',
  ], 'Pixel → surface point → estimated centre')],
  ['Exercise 5 · Movement', 'Open, approach, close, lift', [
    p('The end effector is <code>r_hand</code>. Use <code>client.move_cartesian(Pose(position, orientation))</code> for a world-frame hand target in metres and an <code>[x, y, z, w]</code> quaternion. The hand target needs an offset from the estimated centre to place the fingers around the ball.'),
    p('Start with an open hand above the ball. Set the wrist orientation, descend without striking the table, and close with <code>self.move_fingers(closure)</code>. Lift while maintaining the grip.'),
    definitions('en', [
      ["End effector", "The robot part used to perform the task, here the right hand."],
      ["[x, y, z, w]", "Unit quaternion representing the hand’s rotation. x, y, z are its vector components and w is the scalar component. Position is a separate input."],
    ]),
    ask('Try closing above or to the side of the ball. Then align the hand before you close and lift. This model assumes an aligned grip holds until you open.'),
  ], lab('pickup')],
  ['Exercise 5 · Assignment', 'Find, grasp and lift the green ball', [
    p('Switch to Studio’s <b>Normal Mode</b> and open <b>Examples &amp; Exercises → Course Exercises (1–5) → Exercise 5</b>. Complete both <code>Grasper</code> methods in <code>exercise_5.py</code> and keep their names. Use the supplied client and leave gravity on.'),
    p('<code>Grasper(client, eye)</code> uses <code>l_eye</code> by default and also accepts <code>r_eye</code>. The green ball has a 2.5 cm radius. Use the starter helpers to read colour and depth, recover the world position and move the fingers.'),
    p('At return, the ball must still be held, with its bottom at least <b>5 cm vertically above the tabletop</b>.'),
    p(`${exerciseBrief(5)} · <a href="${exercise}/exercise_5.py">Starter file</a> · <a href="${exercise}/exercise_5_tester.py">Tester source</a>`),
  ], sequence([
    '<code>find_the_ball()</code> takes no arguments and returns the green ball’s centre <code>(u, v)</code> in pixels.',
    '<code>grasp(center)</code> uses depth to locate the ball in 3D, closes the fingers, lifts the ball and returns <code>0</code> on success.',
    'Select <b>Run Exercise Tester</b>. It checks the vertical clearance, force-bearing contact with a hand and the return value <code>0</code>.',
  ], 'What to implement and check')],
];

const universityCs = [
  ['Cvičení 5', 'Uchopte <em>míček</em>', [
    p('iCub má kamerou najít zelený míček, obemknout ho pravou rukou a zvednout ho ze stolu. Úchop musí míček udržet i poté, co ztratí oporu o stůl.'),
    ask('Najděte ve videu přípravnou polohu ruky, sevření prstů a zvednutí. Kdy míček opustí stůl?'),
  ], clipCs],
  ['Plánování úchopu', 'Zvolte, kde a jak míček držet', [
    p('Úchop zahrnuje polohu a orientaci zápěstí, konfiguraci prstů a kontakty s předmětem. Přesný úchop využívá konečky prstů. Při silovém úchopu prsty předmět obepínají a může ho podpírat i dlaň.'),
    p('Pro míček o poloměru 2,5 cm zvolte dosažitelnou přípravnou polohu s prostorem pro otevření ruky. Miřte na kontakty na různých stranách míčku a nechte ruce odstup od desky stolu.'),
  ], sequence([
    '<b>Příprava</b> · Otevřete ruku a nastavte zápěstí nad míčkem.',
    '<b>Přiblížení a sevření</b> · Spusťte ruku do polohy, kde se míčku může dotknout více prstů.',
    '<b>Zvednutí a držení</b> · Zvedněte míček a ověřte, že zůstává v ruce.',
  ], 'Tři fáze úchopu ve cvičení 5')],
  ['Coulombovo tření', 'Kdy kontakt neproklouzne', [
    eq('‖<b>f</b><sub>t</sub>‖ ≤ μ f<sub>n</sub> &nbsp; · &nbsp; f<sub>n</sub> ≥ 0 &nbsp; · &nbsp; θ = arctan μ'),
    p(`Normálová síla ${inlineMath('<i>f</i><sub>n</sub>')} tlačí dovnitř. Tečná síla ${inlineMath('<b>f</b><sub>t</sub>')} působí podél povrchu. Součinitel statického tření ${inlineMath('μ')} určuje poloviční úhel kužele ${inlineMath('θ')}. Požadovanou sílu mimo kužel kontakt bez prokluzu neudrží.`),
    definitions('cs', [
      ["fₙ, fₜ", "Velikost síly kolmo dovnitř a vektor tečné síly v kontaktu, v newtonech. Značka ‖…‖ udává délku vektoru."],
      ["μ, θ", "Bezrozměrný součinitel statického tření a úhel mezi normálou a okrajem kužele. Arkustangens je úhel, jehož tangens je μ."],
      ["Třecí kužel", "Množina sil, které může prst přenést bez prokluzu. Silnější sevření dovolí větší sílu podél povrchu."],
    ]),
    question(`Snižujte ${inlineMath('μ')} při stejném sevření. Co se změní?`, `Třecí kužely se zúží. Jakmile síly potřebné k udržení předmětu leží mimo kužely, úchop proklouzne.`),
  ], lab('friction')],
  ['Zvedání proti gravitaci', 'Silnější sevření umožní větší tření', [
    eq('2 μ f<sub>n</sub> ≥ mg'),
    p(`V tomto statickém příkladu nesou dva protilehlé bodové kontakty ve stejné výšce tíhu napůl. Každý potřebuje tečnou sílu ${inlineMath('<i>mg</i>/2')} směrem vzhůru. Vodorovné tlaky se vyruší.`),
    p('Silnější sevření zvyšuje dostupnou tečnou sílu v kontaktu. Ve cvičení 5 při pomalém zvedání lépe poznáte, zda míček prokluzuje, nebo zda ho prsty odstrčily už při sevření.'),
    definitions('cs', [
      ["fₙ, μ", "Síla sevření na jeden prst v newtonech a součinitel statického tření. Každý prst přenese tečnou sílu nejvýše μfₙ."],
      ["m, g, mg", "Hmotnost v kilogramech, tíhové zrychlení (asi 9,81 m/s²) a tíha v newtonech."],
    ]),
    question(`Nastavte ${inlineMath('μ')} na 0,25. Jakou silou musí každý prst svírat předmět o hmotnosti 0,10 kg?`, `Přibližně 1,96 N na prst. Každý kontakt nese polovinu tíhy, takže minimální normálová síla je ${inlineMath('mg/(2μ)')}.`),
  ], lab('friction')],
  ['Síly a momenty v kontaktu', 'Započítejte rameno síly', [
    eq('<b>w</b><sub>i</sub> = (<b>f</b><sub>i</sub>, <b>r</b><sub>i</sub> × <b>f</b><sub>i</sub>)'),
    p('Vektor „wrench“ sdružuje sílu (N) a moment síly (N·m). <b>r</b><sub>i</sub> vede od zvoleného počátku předmětu ke kontaktu <i>i</i>. Před sčítáním vyjádřete všechny síly i momenty ve společné soustavě.'),
    definitions('cs', [
      ["i, wᵢ", "Index kontaktu a vektor síly a momentu tohoto kontaktu."],
      ["fᵢ, rᵢ", "Síla v kontaktu a vektor od zvoleného počátku ke kontaktu. Vektorový součin rᵢ × fᵢ udává moment vůči tomuto počátku."],
    ]),
    p('Ve statické rovnováze součet sil a momentů kontaktů vyrovnává vnější zatížení. Při zvedání působíte vzhůru proti tíze a potřebujete také vyrovnávat momenty od nesouměrných kontaktů nebo vnějších poruch.'),
  ], sequence([
    'Radiální tlak na kouli prochází jejím středem a má vůči němu nulový moment.',
    'Svislá síla na boku míčku vytváří moment vůči středu.',
    'Stejné síly vzhůru v protilehlých kontaktech nesou tíhu a jejich momenty se vyruší.',
  ], 'Momenty vůči středu předmětu')],
  ['Prostor sil a momentů úchopu (GWS)', 'Sečtěte účinky jednotlivých kontaktů', [
    p('GWS je množina výsledných sil a momentů dosažitelných při daném modelu kontaktu a omezení sil. Každý prostorový třecí kužel nahraďte několika hraničními paprsky a převeďte jejich síly na vektory sil a momentů.'),
    p('Při společném limitu součtu normálových sil normalizujte každý paprsek na jednotkovou normálovou sílu a vynásobte ho limitem. Konvexní obal výsledných vektorů a nuly tvoří hledaný mnohostěn.'),
    definitions('cs', [
      ["Fₓ, Fᵧ", "Výsledná vodorovná a svislá síla v newtonech. V diagramu je vodorovná složka nulová."],
      ["τ/R", "Krouticí moment τ dělený vzdáleností R kontaktu od středu. Obě osy grafu tak mají jednotku newton."],
      ["μ", "Součinitel statického tření. Větší μ umožní při stejném sevření větší tečnou sílu v kontaktu."],
      ["Konvexní obal", "Nejmenší konvexní oblast obsahující dané body včetně nuly. Zahrnuje kombinace dostupných sil v kontaktech."],
    ]),
    ask(`Řez modeluje dva protilehlé kontakty ve vzdálenosti ${inlineMath('R')} od středu. Nastavte nulový moment, pak ho zvyšte a sledujte, kolik síly vzhůru zbývá.`),
  ], lab('wrench')],
  ['Kvalita úchopu', 'Jakému zatížení úchop odolá?', [
    p(`Silový uzávěr znamená, že úchop odolá síle i momentu v každém směru. Dva tvrdé bodové kontakty nevyrovnají moment kolem své spojnice. ${closure}`),
    p(`Ferrariho–Cannyho ${inlineMath('ε')} měří rezervu v nejméně odolném směru. Čím větší koule se vejde kolem nuly v prostoru sil a momentů, tím větší je rezerva. ${ferrari}`),
    definitions('cs', [
      ["Fₓ, Fᵧ", "Výsledná vodorovná a svislá síla v newtonech. V diagramu je vodorovná složka nulová."],
      ["τ/R", "Krouticí moment τ dělený vzdáleností R kontaktu od středu. Obě osy grafu tak mají jednotku newton."],
      ["μ", "Součinitel statického tření. Větší μ umožní při stejném sevření větší tečnou sílu v kontaktu."],
      ['ε v celém GWS', 'Poloměr největší koule se středem v nule v celém prostoru sil a momentů úchopu. Pro srovnání použijte stejnou normu, limit sil i měřítko momentu. Silový uzávěr vyžaduje kladný poloměr.'],
    ]),
    ask('Zvyšujte sílu a moment, až bod opustí vybarvenou oblast. Čárkovaná kružnice ukazuje poloměr v tomto řezu. Pro prostorový úchop je potřeba rezerva ve všech šesti směrech.'),
  ], lab('quality')],
  ['Eigengraspy', 'Mnoho kloubů, několik parametrů', [
    eq('<b>q</b> = <b>q</b><sub>0</sub> + E<b>a</b>'),
    p(`Každý sloupec ${inlineMath('E')} popisuje jeden společný pohyb prstů. S několika koeficienty ${inlineMath('a')} je plánování jednodušší a výběr poloh menší. ${ciocarlie}`),
    definitions('cs', [
      ["q, q₀", "Úhly kloubů prstů při zvoleném úchopu a ve výchozí konfiguraci."],
      ["E, a", "Matice směrů změny konfigurace (eigengraspů) a koeficienty, které určují posun v každém směru."],
      ['PCA', 'Analýza hlavních komponent hledá hlavní směry změn mezi vzorovými polohami. Ty lze použít jako sloupce matice E.'],
    ]),
    p('Ve cvičení 5 pohybuje <code>move_fingers(closure)</code> deseti klouby v rámci jejich mezí jedinou hodnotou od 0 do 1.'),
    ask('Změňte společné ohnutí a pak zvýhodněte vnější prsty. Kolik kloubových úhlů řídí dva vstupy?'),
  ], lab('posture')],
  ['Cvičení 5 · RGB', 'Najděte míček v obraze', [
    p('Doplňte <code>Grasper.find_the_ball()</code>. Konfigurace otevře <code>l_eye</code>. Načtěte <code>self.get_rgb()</code> a najděte kompaktní zelenou oblast. Kvůli osvětlení použijte toleranci barev.'),
    p('Vraťte střed vybrané oblasti jako <code>(u, v)</code> v pixelech. Souřadnice <i>u</i> je sloupec, <i>v</i> je řádek. Pro přístup k hloubce použijte <code>depth[v, u]</code> s platnými celočíselnými indexy.'),
    question('Ze kterých pixelů určíte střed?', 'Použijte souvislou zelenou oblast na desce stolu. Její střed určuje pixel pro odečet hloubky.'),
  ], eyeCs],
  ['Cvičení 5 · Hloubka', 'Najděte bod ve světové soustavě', [
    p(`V <code>Grasper.grasp(center)</code> použijte odpovídající snímek z <code>self.get_depth()</code>. Původní hodnotu hloubkového bufferu <code>d</code> (0–1) a sloupec a řádek pixelu <code>u, v</code> předejte do <code>self.get_3d_point(u, v, d)</code>, která ji s pixelem převede na světové souřadnice. ${depthDoc}`),
    p('Paprsek protne viditelný povrch před středem. Pro paprsek procházející středem koule přičtěte jeden poloměr (0,025 m) v jednotkovém směru od zornice k povrchu. Při nepřesné poloze pixelu středu jde o aproximaci.'),
  ], sequence([
    '<b>Pixel</b> · <code>(u, v)</code> určuje paprsek pohledu.',
    '<b>Hloubka</b> · <code>get_3d_point(u, v, d)</code> na něm najde viditelný povrch.',
    '<b>Poloměr</b> · Po centrálním paprsku pokračujte o 0,025 m k odhadu středu míčku.',
  ], 'Pixel → bod na povrchu → odhad středu')],
  ['Cvičení 5 · Pohyb', 'Otevřete, přibližte, sevřete a zvedněte', [
    p('Koncový člen je <code>r_hand</code>. Pro cíl ruky ve světové soustavě použijte <code>client.move_cartesian(Pose(position, orientation))</code> s polohou v metrech a kvaternionem <code>[x, y, z, w]</code>. Cíl posuňte vůči středu míčku tak, aby ho prsty obemkly.'),
    p('Začněte s otevřenou rukou nad míčkem. Nastavte zápěstí, klesněte bez nárazu do stolu a sevřete prsty pomocí <code>self.move_fingers(closure)</code>. Potom ruku zvedněte se sevřenými prsty.'),
    definitions('cs', [
      ["Koncový člen", "Část robota, která provádí úlohu, zde pravá ruka."],
      ["[x, y, z, w]", "Jednotkový kvaternion popisující natočení ruky. x, y, z jsou jeho vektorové složky a w je skalární složka. Poloha se zadává zvlášť."],
    ]),
    ask('Zkuste sevřít prsty nad míčkem nebo vedle něj. Pak ruku srovnejte, sevřete prsty a zvedněte ji. V tomto modelu správně umístěné prsty drží míček až do otevření.'),
  ], lab('pickup')],
  ['Cvičení 5 · Zadání', 'Najděte, uchopte a zvedněte zelený míček', [
    p('Přepněte do <b>Normálního režimu</b> Studia a zvolte <b>Příklady &amp; Cvičení → Course Exercises (1–5) → Exercise 5</b>. Doplňte obě metody třídy <code>Grasper</code> v souboru <code>exercise_5.py</code> a zachovejte jejich názvy. Použijte předaný objekt <code>client</code> a nechte zapnutou gravitaci.'),
    p('<code>Grasper(client, eye)</code> používá výchozí oko <code>l_eye</code> a přijímá i <code>r_eye</code>. Zelený míček má poloměr 2,5 cm. Využijte pomocné metody pro čtení barvy a hloubky, výpočet polohy ve světě a pohyb prstů.'),
    p('Při návratu z metody musí robot stále držet míček a jeho spodní okraj musí být <b>alespoň 5 cm svisle nad deskou stolu</b>.'),
    p(`${exerciseBrief(5, 'cs')} · <a href="${exercise}/exercise_5.py">Šablona</a> · <a href="${exercise}/exercise_5_tester.py">Zdroj testeru</a>`),
  ], sequence([
    '<code>find_the_ball()</code> je bez argumentů a vrátí střed zeleného míčku <code>(u, v)</code> v pixelech.',
    '<code>grasp(center)</code> určí polohu míčku v prostoru z hloubky, sevře prsty, zvedne míček a při úspěchu vrátí <code>0</code>.',
    'Klikněte na <b>Spustit tester cvičení</b>. Tester ověří svislou vzdálenost, silový kontakt s rukou a návratovou hodnotu <code>0</code>.',
  ], 'Co doplnit a jak to ověřit')],
];

const kids = [
  ['Exercise 5', 'How does iCub <em>pick up a ball</em>?', [
    p('iCub looks for a green ball, moves its hand around it, and lifts it off the table.'),
    ask('Play the clip. Find the ball in the little camera view. When does it leave the table in the big view?'),
  ], clipEn],
  ['Grip', 'Help the ball stay between two fingers', [
    p('When you pick up something slippery, your fingers slide more easily. Friction is the force that resists sliding and helps you hold it up.'),
    question('Turn down the friction until the ball slips. Can a stronger squeeze hold it again?', 'Try increasing the squeeze. At the same friction, pressing harder helps the fingers hold the ball.'),
  ], lab('friction')],
  ['Studio activity', 'Watch where the hand goes', [
    p('Switch to pyCub Studio and open <b>Kid GUI (Buttons)</b>. Find the <b>Right arm</b> panel and the <b>Elbow</b> row.'),
    ask('Press <b>Bend</b> and watch where the hand goes. Then press <b>Straighten</b>. Which move brought the hand closer to the robot?'),
  ], photo(`${shared}/assets/right-arm-en.png`, 'Right arm panel with the Bend and Straighten buttons', 'pyCub Studio · Elbow row in the Right arm panel')],
  ['Try a grasp', 'Lift the ball to the dashed line',
    [
      p('Slide the open hand around the ball. Press <b>Close fingers</b> and try lifting. Watch the bottom of the ball.'),
      ask('Can you keep the ball in the hand and lift it 5 cm above the table? What happens if you open the fingers up there?'),
    ], lab('pickup')],
  ['Exercise 5 · Your challenge', 'Find it, then lift it 5 cm', [
    p('Play the clip and point to the green ball in iCub’s camera picture. Say “find”, “reach”, “close” and “lift” as iCub does each step.'),
    ask('Try it with a soft ball and your own hand. Use a ruler to lift the bottom of the ball at least 5 cm above the table. Can you stop and hold it there?'),
    p('In <b>Normal Mode</b>, the full assignment uses Python to find the ball in the camera picture and control the fingers.'),
  ], clipEn],
];

const kidsCs = [
  ['Cvičení 5', 'Jak iCub <em>zvedne míček</em>?', [
    p('iCub hledá zelený míček, obemkne ho rukou a zvedne ho ze stolu.'),
    ask('Pusť video. Najdi míček v malém okně s kamerou. Kdy ve velkém záběru opustí stůl?'),
  ], clipCs],
  ['Držení', 'Udrž míček mezi dvěma prsty', [
    p('Když zvedáš něco kluzkého, prsty po povrchu snadno sklouznou. Tření je síla, která brání klouzání. Proto pomáhá prstům předmět udržet.'),
    question('Zmenši tření, až míček vyklouzne. Pomůže silnější sevření?', 'Zkus ho sevřít silněji. Při stejném tření pomůže větší tlak prstů míček udržet.'),
  ], lab('friction')],
  ['Úkol ve Studiu', 'Sleduj robotovu ruku', [
    p('Přepni do pyCub Studia a otevři <b>Dětské ovládání (Tlačítka)</b>. V panelu <b>Pravá ruka</b> najdi řádek <b>Loket</b>.'),
    ask('Stiskni <b>Ohnout</b> a sleduj, kam ruka jde. Potom stiskni <b>Natáhnout</b>. Který pohyb přiblížil ruku k tělu robota?'),
  ], photo(`${shared}/assets/right-arm-cs.png`, 'Panel Pravá ruka s tlačítky Ohnout a Natáhnout', 'pyCub Studio · Řádek Loket v panelu Pravá ruka')],
  ['Vyzkoušej úchop', 'Zvedni míček k čárkované čáře',
    [
      p('Posuň otevřenou ruku kolem míčku. Stiskni <b>Sevři prsty</b> a zkus ruku zvednout. Sleduj spodní okraj míčku.'),
      ask('Dokážeš míček zvednout 5 cm nad stůl a udržet ho v ruce? Co se stane, když nahoře rozevřeš prsty?'),
    ], lab('pickup')],
  ['Cvičení 5 · Tvůj úkol', 'Najdi míček a zvedni ho o 5 cm', [
    p('Pusť video a ukaž zelený míček v obraze z kamery. Říkej „najdi“, „přibliž ruku“, „sevři“ a „zvedni“, jak iCub jednotlivé kroky provádí.'),
    ask('Zkus to s měkkým míčkem a vlastní rukou. Pomocí pravítka zvedni spodní okraj míčku alespoň 5 cm nad stůl. Dokážeš ho v té výšce chvíli udržet?'),
    p('Celé cvičení v <b>Normálním režimu</b> používá program v Pythonu, který hledá míček v obraze a ovládá prsty.'),
  ], clipCs],
];
buildDeck(import.meta.url, {
  number: 5,
  title: { en: 'Grasping', cs: 'Uchopování' },
  stylesheet: 'grasping.css',
  en: { university, kids: kids },
  cs: { university: universityCs, kids: kidsCs },
});
