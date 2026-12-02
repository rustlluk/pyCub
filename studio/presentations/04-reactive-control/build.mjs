import { buildDeck, definitions, equation as eq, exerciseBrief, inlineMath, question, steps as sequence } from '../build-deck.mjs';

const exercise = '../../../exercises/exercise_4';
const p = text => `<p>${text}</p>`;
const ask = text => `<aside>${text}</aside>`;
const lab = name => `<div class="lab" data-lab="${name}"></div>`;
const clip = (label, caption) => `<figure class="photo">
  <video controls playsinline preload="metadata" poster="assets/exercise-4.jpg" aria-label="${label}">
    <source src="assets/exercise-4.webm" type="video/webm">
    <source src="assets/exercise-4.mp4" type="video/mp4">
  </video>
  <figcaption>${caption}</figcaption>
</figure>`;
const clipEn = clip('Four simulator runs in which iCub moves away from falling balls',
  'Studio viewport · Four runs in order. A ball falls toward the leg, then the arm. The last two runs combine the leg with one arm and then both arms.');
const clipCs = clip('Čtyři běhy simulátoru, ve kterých iCub uhýbá padajícím míčkům',
  'Záběr ze Studia · Čtyři pokusy za sebou. Míček padá nejdřív k noze, potom k paži. V posledních dvou pokusech padají míčky k noze a jedné paži, potom k noze a oběma pažím.');
const photo = (path, alt, caption) => `<figure class="photo">
  <img src="${path}" alt="${alt}">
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
const armEn = skinPair('r_forearm', 'en', 'Ball above the right forearm, with blue sensors on the arm',
  'Red sensors just below the ball on the right forearm');
const armCs = skinPair('r_forearm', 'cs', 'Míček nad pravým předloktím, čidla na předloktí jsou modrá',
  'Červená čidla přímo pod míčkem na pravém předloktí');
const legEn = skinPair('l_lower_leg', 'en', 'Ball above the raised left shin, with blue sensors on the leg',
  'Red sensors where the ball touches the left shin');
const legCs = skinPair('l_lower_leg', 'cs', 'Míček nad zvednutou levou holení, čidla na noze jsou modrá',
  'Červená čidla na levé holeni v místě dotyku s míčkem');
const shelfEn = sequence([
  'The robot reaches for a cup on a shelf.',
  'Its forearm touches the shelf edge outside the camera’s view.',
  'The forearm sensors report where it touched. The robot can stop and try a different path.',
], 'Reaching into a shelf');
const shelfCs = sequence([
  'Robot sahá po hrnku na polici.',
  'Předloktím zavadí o hranu police mimo záběr kamery.',
  'Čidla na předloktí zaznamenají místo dotyku. Robot může zastavit a zkusit jiný pohyb.',
], 'Sahání pro hrnek na polici');
const graspEn = photo('assets/grasp-approach.jpg', 'Close-up of iCub’s open hand reaching for a green ball on a table',
  'pyCub Studio · iCub reaches for the ball');
const graspCs = photo('assets/grasp-approach.jpg', 'Detail otevřené ruky iCuba nad zeleným míčkem na stole',
  'pyCub Studio · iCub sahá po míčku');
const posterEn = sequence([
  'A person touches the robot’s arm to guide its hand to the right spot.',
  'The robot keeps its hand against the poster while the person fastens it.',
], 'Helping a person hang a poster');
const posterCs = sequence([
  'Člověk dotykem na paži navede ruku robota na správné místo.',
  'Robot přidrží plakát u stěny, zatímco ho člověk připevní.',
], 'Společné věšení plakátu');
const reading = (label, url) => `<a href="${url}">${label}</a>`;
const icubSkin = reading('Del Prete', 'https://www.iit.it/documents/175012/591433/delprete.pdf/ea0f6af6-1f12-f649-430f-b2d04565add1#page=24');
const gelSight = reading('Yuan et al.', 'https://people.csail.mit.edu/yuan_wz/GelSight1/ICRA15_2740_FI.pdf');
const touchGuidance = reading('Armleder et al.', 'https://doi.org/10.1002/aisy.202100047');
const whitney = reading('Whitney (1969)', 'https://doi.org/10.1109/TMMS.1969.299896');
const buss = reading('Buss (2009)', 'https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/iksurvey.pdf');
const wampler = reading('Wampler (1986)', 'https://doi.org/10.1109/TSMC.1986.289285');

const university = [
  ['Exercise 4', 'Reactive control and <em>robotic skins</em>', [
    p('iCub uses its artificial skin to decide which limb should move and in which direction. Exercise 4 turns that decision into joint velocities with resolved-rate motion control (RRMC).'),
    ask('Watch the four runs. Which limb moves when the first ball reaches it? What changes when several balls fall?'),
  ], clipEn],
  ['Feedback loop', 'React to the latest sensor reading', [
    p('A falling ball can reach different links at different times. Each time the tester observes a new simulation step, <code>RRMC.process()</code> reads the current skin data and decides what to command.'),
    p('RRMC specifies the velocity of a point along the coordinate axes, then resolves it into joint rates at the current pose. As the limb moves, the same joint rates can produce a different Cartesian velocity.'),
  ], sequence([
    'Read the active taxels and current joint configuration.',
    'Choose a retreat velocity and convert it into joint rates.',
    'Send the command. The tester advances physics and the skin is sampled again.',
  ], `One cycle of reactive control · ${whitney}`)],
  ['Skin in the simulator', 'Which taxels detect the ball?', [
    p('Each dot is one simulated skin sensor, or taxel. Select <b>Show contact</b> to see which taxels turned red when the ball reached iCub’s right forearm.'),
    question('Where do the active taxels appear?', 'They form a patch just below the ball. The controller can use their positions to estimate where the ball was detected.'),
  ], armEn],
  ['Skin in the simulator', 'A different link detects the ball', [
    p('In a separate run, the ball lands on the raised left shin. Select <b>Show contact</b> to see where the red patch appears this time.'),
    question('Which link should the controller respond to in this run?', 'The left lower leg. Its taxels give the controller a local measurement on that link.'),
  ], legEn],
  ['Why robots use skin', 'Locate contact outside the camera’s view', [
    p('Skin on the forearm, torso, and other surfaces measures contact at the body part that was touched. A controller can use this location to decide whether to stop, retreat, or change its path.'),
    p(`Whole-body tactile sensing on iCub · ${icubSkin}`),
  ], shelfEn],
  ['Why robots use skin', 'Adjust a grasp while holding an object', [
    p('A camera can guide the hand toward an object. Once the fingers enclose it, the contact surfaces may be hidden. Fingertip sensors can measure contact pressure, and some can detect the start of slip.'),
    question('What can the controller do when an object begins to slip?', 'It can increase the grip force a little or change the grasp. For a fragile object, the force must also stay below what would damage it.'),
    p(`Detecting early slip with GelSight · ${gelSight}`),
  ], graspEn],
  ['Human–robot interaction', 'Guide a robot through touch', [
    p('In a guidance mode, pressure on an arm’s skin gives the controller an input. In the poster experiment, a person used that input to move the robot’s hand along the wall to the desired position.'),
    question('Why does the robot need to know what task it is doing?', 'During guidance, the controller can follow a touch. During an automatic motion, an unexpected touch could instead prompt it to pause.'),
    p(`Tactile guidance during a shared task · ${touchGuidance}`),
  ], posterEn],
  ['Skin processing', 'Find one contact per touched link', [
    p('A taxel is a skin sensing point. In pyCub, rays extend outward from each taxel, perpendicular to the skin. This direction is its normal. For each link, <code>activated_skin_points</code> and <code>activated_skin_normals</code> contain matching world-frame entries at the same indices.'),
    p('Group nearby active points <b>on each link</b>, for example by connecting points within a distance threshold suited to taxel spacing. Keep the largest connected group by taxel count.'),
    question('Activate both patches. Which cluster wins?', 'Cluster A has six active taxels and B has three. Use the indices of A to select both the points and their corresponding normals.'),
  ], lab('skin')],
  ['Retreat velocity', 'Move against the skin normal', [
    p('Use the centroid (average position) of the selected cluster as a representative point <i>p</i>. Average its outward normals and normalize the result to get <i>n̂</i>. Check the norm before dividing.'),
    eq('<b>v</b><sub>d</sub> = −<i>s</i><b>n̂</b> &nbsp; (speed <i>s</i> in m/s)'),
    p('The outward skin normal points toward the sensed obstacle. The negative direction is the requested retreat. Express this velocity and the Jacobian in a common frame.'),
    definitions('en', [
      ["p", "Mean position of the active points, in metres in a common frame."],
      ["n̂", "Unit vector along their average outward normal. The hat denotes length 1."],
      ["v<sub>d</sub>, s", "Desired retreat velocity vector and its speed, in m/s. The minus sign reverses the normal."],
    ]),
    question('Which arrow should iCub follow?', 'Follow the green retreat arrow, opposite the outward normal. Reversing the sign sends the limb toward the ball.'),
  ], lab('skin')],
  ['Differential kinematics', 'The Jacobian depends on the pose', [
    eq('<b>v</b> = J(<b>q</b>) <b>q̇</b> &nbsp; · &nbsp; J<sub>ij</sub> = ∂p<sub>i</sub>/∂q<sub>j</sub>'),
    p('Each column gives the point’s linear velocity from one joint moving at 1 rad/s. In 3D the position Jacobian has 3 rows and one column per joint. The geometric Jacobian also has 3 angular rows.'),
    definitions('en', [
      ["p, v", "Position and linear velocity of the point in a fixed frame."],
      ["q, q̇", "Joint angles and their rates of change in rad/s. A dot above a symbol means a time derivative."],
      ["J(q), Jᵢⱼ", "Jacobian matrix at the current angles. Entry i, j is how much coordinate pᵢ changes per small change in joint angle qⱼ, with other joints fixed. ∂ marks this partial derivative."],
    ]),
    question('Straighten the arm to 0°. Can the tip move horizontally at that instant?', 'At that pose the joint rotations give the tip vertical velocity only. A slight bend restores a horizontal component.'),
  ], lab('arm')],
  ['Inverse and pseudoinverse', 'Solve for the joint rates', [
    eq('<b>q̇</b> = J<sup>−1</sup><b>v</b><sub>d</sub> &nbsp; or &nbsp; <b>q̇</b> = J<sup>+</sup><b>v</b><sub>d</sub>'),
    p('A square, full-rank Jacobian has a unique exact solution. Use a linear solve for that case. The Moore–Penrose pseudoinverse also handles rectangular and rank-deficient matrices. It minimizes velocity error, then picks the smallest joint-rate norm among ties.'),
    definitions('en', [
      ["q̇, v<sub>d</sub>", "Joint angular velocities in rad/s and desired Cartesian retreat velocity in m/s."],
      ["J⁻¹, J⁺", "Inverse and pseudoinverse of the matrix J that maps joint rates to point velocity."],
      ["σ", "Singular value, the amount of point velocity the Jacobian produces per unit joint rate in a corresponding direction. A zero value marks a lost direction."],
      ["diag(a, b)", "Matrix with a and b on the diagonal and zeros elsewhere."],
    ]),
    p(`A small nonzero singular value ${inlineMath('σ')} gives gain ${inlineMath('1/σ')} in its direction. Near a singularity even a modest retreat can demand very high joint rates. At ${inlineMath('σ = 0')} that component is discarded.`),
  ], sequence([
    `Example at one pose with ${inlineMath('J = diag(0.50, 0.02) m/rad')} and a target speed of 0.10 m/s along either axis.`,
    `Along the first axis, the required rate is ${inlineMath('0.10 / 0.50 = 0.20 rad/s')}.`,
    `Along the second axis, the required rate is ${inlineMath('0.10 / 0.02 = 5.00 rad/s')}.`,
  ], 'Two independent directions in a simplified Jacobian')],
  ['Jacobian transpose', 'Take a step in joint space', [
    eq('<b>q̇</b> = α J<sup>T</sup><b>v</b><sub>d</sub> &nbsp; (α &gt; 0)'),
    p(`The transpose maps the desired velocity to a joint-space direction. The achieved velocity is ${inlineMath('αJJ<sup>T</sup><b>v</b><sub>d</sub>')}, so its speed and direction depend on the pose and gain. Weak directions get small commands.`),
    definitions('en', [
      ["q̇, v<sub>d</sub>", "Joint angular velocities in rad/s and desired Cartesian retreat velocity in m/s."],
      ["J, Jᵀ", "Jacobian and its transpose, which swaps rows and columns."],
      ["α", "Positive gain that scales the commanded joint rates."],
    ]),
    ask('At an elbow angle of 60°, switch between Pseudoinverse and Transpose. Compare the direction and length of the achieved velocity arrow.'),
  ], lab('arm')],
  ['Damped least squares', 'Trade velocity accuracy for smaller joint rates', [
    eq('min<sub><b>q̇</b></sub> ‖J<b>q̇</b> − <b>v</b><sub>d</sub>‖² + λ²‖<b>q̇</b>‖²'),
    eq('<b>q̇</b> = J<sup>T</sup>(JJ<sup>T</sup> + λ²I)<sup>−1</sup><b>v</b><sub>d</sub> &nbsp; (λ &gt; 0)'),
    p(`Use a linear solve for the parenthesized system. The gain becomes ${inlineMath('σ/(σ² + λ²)')}. A larger λ can reduce the joint rates while increasing the retreat velocity error.`),
    definitions('en', [
      ["q̇, v<sub>d</sub>", "Joint angular velocities in rad/s and desired Cartesian retreat velocity in m/s."],
      ["J, Jᵀ, I", "Jacobian, its transpose, and the identity matrix (ones on the diagonal). Superscript −1 means matrix inverse."],
      ["λ, σ", "Damping and a singular value of J, both in m/rad here. The λ slider sets the cost of large joint rates."],
      ["min, ‖…‖", "Choose the rates that minimize the sum of squared lengths. The two lengths measure velocity error and joint-rate magnitude."],
    ]),
    ask('Set the elbow to 5°. Compare Pseudoinverse with Damped least squares, then raise λ. Read both norms.'),
  ], lab('arm-damped')],
  ['Exercise API', 'Use the Jacobian of the touched link', [
    p('Map the skin link to its chain with <code>self.get_body_part_from_skin_part(skin_part)</code>. Request <code>jac, joints = client.compute_jacobian(chain, end=skin_part)</code>.'),
    p(`Use the first three rows for linear velocity at the link origin. For a centroid offset <b>r</b> from that origin, each column becomes ${inlineMath('<b>j</b><sub>v</sub> + <b>j</b><sub>ω</sub> × <b>r</b>')}, all in the Jacobian frame. Using the origin alone approximates motion at the contact.`),
    definitions('en', [
      ["j<sub>v</sub>, j<sub>ω</sub>", "Linear and angular parts of the Jacobian column for one joint."],
      ["r", "Vector from the link origin to the contact in metres. The cross product × gives the extra linear velocity at that offset."],
    ]),
    p('Check that the column count matches the joint list. Keep the returned column order when passing rates in rad/s to <code>client.move_velocity(joints, rates)</code>.'),
  ], sequence([
    '<code>r_forearm</code> belongs to <code>right_arm</code>.',
    '<code>end="r_forearm"</code> sets the Jacobian tip at the forearm link.',
    'The arm chain starts at <code>chest</code>. Rotate the world-frame retreat velocity into that frame before solving.',
  ], 'Example arm contact')],
  ['Simultaneous contacts', 'Send one command per joint', [
    p('Distinct limbs can be controlled independently. If two contacted links share joints, collect their rows into one task over the union of joints, with zero columns for joints outside each chain. A damped solve can balance conflicting requests.'),
    p('Apply joint speed limits before issuing commands. Track the joints commanded on the previous step. Stop joints that are no longer needed with <code>client.stop_robot(joints)</code>.'),
  ], sequence([
    'Pick one cluster per active skin link.',
    'Resolve all active retreat tasks and issue a single rate for each affected joint.',
    'Check for released contacts and stop only the joints whose tasks have ended.',
  ], 'Control step with more than one touched link')],
  ['Compare controllers', 'Check direction, speed and release', [
    p(`Start with a single contact. Compare the initial measured link velocity with the requested retreat. The component along ${inlineMath('−n̂')}, the direction opposite to the outward normal, should be positive. Compare the achieved speed in m/s and peak joint rate in rad/s across methods.`),
    p('Then replay a multi-limb case. Check that each touched limb reacts and that releasing one contact does not stop another limb’s active response.'),
    p(`Jacobian methods · ${buss} · ${wampler}`),
  ], clipEn],
  ['Contact and release', 'Release one contact at a time', [
    p('Each button represents a ball detected near a different link. The dashed segment marks where the limb was before moving away.'),
    ask('Turn on both arms and the leg. Remove the ball near the left arm. Which retreat commands should still be active?'),
    p('This model treats the limbs as independent and illustrates the requested motion. A controller must account for shared joints and limits.'),
  ], lab('retreat')],
  ['Exercise 4 · Assignment', 'Make every touched limb retreat', [
    p('Switch to Studio’s <b>Normal Mode</b> and open <b>Examples &amp; Exercises → Course Exercises (1–5) → Exercise 4</b>. Implement <code>process()</code> in <code>RRMC</code> in <code>exercise_4.py</code> and keep those names. Use the client passed to <code>RRMC(client)</code>, leave gravity on and let the tester call <code>update_simulation()</code>.'),
    p('For each touched skin part, use one contact from its largest cluster of activated taxels (skin sensors). Use resolved-rate motion control to command joint velocities that move every touched part against its contact normal.'),
    p('Select <b>Run Exercise Tester</b>. Studio advances automatically through four scenarios. Assess success by watching whether every touched limb moves away.'),
    p(`${exerciseBrief(4)} · <a href="${exercise}/exercise_4.py">Starter file</a>`),
  ], sequence([
    'Leg',
    'Arm',
    'Leg and arm',
    'Leg and both arms',
  ], 'Four scenarios to judge by observation')],
];

const universityCs = [
  ['Cvičení 4', 'Reaktivní řízení a <em>robotická kůže</em>', [
    p('iCub pomocí umělé kůže určuje, která končetina má uhnout a kam. Ve cvičení 4 převedete tento požadavek na rychlosti kloubů metodou RRMC (Resolved-Rate Motion Control).'),
    ask('Podívejte se na čtyři běhy. Která končetina se pohne, když k ní dopadne první míček? Co se změní, když padá více míčků?'),
  ], clipCs],
  ['Zpětná vazba', 'Reagujte na aktuální stav', [
    p('Padající míček se může v různých okamžicích dotknout různých článků. Když tester zjistí nový krok simulace, metoda <code>RRMC.process()</code> načte aktuální údaje z kůže a určí povel.'),
    p('RRMC převádí požadovanou rychlost bodu podél souřadnicových os na rychlosti kloubů v aktuální konfiguraci. Při pohybu končetiny mohou stejné kloubové rychlosti vyvolat jinou kartézskou rychlost.'),
  ], sequence([
    'Načtěte aktivní taxely a aktuální polohy kloubů.',
    'Zvolte rychlost úhybu a převeďte ji na rychlosti kloubů.',
    'Odešlete povel. Tester posune simulaci a kůže změří nový stav.',
  ], `Jeden cyklus reaktivního řízení · ${whitney}`)],
  ['Kůže v simulátoru', 'Které taxely zaznamenají míček?', [
    p('Každá tečka představuje jedno čidlo simulované kůže neboli taxel. Po kliknutí na <b>Ukázat dotyk</b> uvidíte, které taxely zčervenaly při dopadu míčku na pravé předloktí iCuba.'),
    question('Kde se objeví aktivní taxely?', 'Tvoří skupinu těsně pod míčkem. Podle polohy těchto taxelů může regulátor odhadnout, kde kůže míček zaznamenala.'),
  ], armCs],
  ['Kůže v simulátoru', 'Míček zaznamená jiný článek', [
    p('V dalším pokusu dopadne míček na zvednutou levou holeň. Klikněte na <b>Ukázat dotyk</b> a všimněte si, kde se tentokrát objeví červené taxely.'),
    question('Který článek má v tomto pokusu uhnout?', 'Levý bérec. Jeho taxely dávají regulátoru informaci o dotyku přímo na tomto článku.'),
  ], legCs],
  ['Proč robot potřebuje kůži', 'Dotyk mimo záběr kamery', [
    p('Čidla na předloktí, trupu a dalších částech těla zaznamenávají dotyk přímo v místě, kde nastal. Podle této informace může regulátor rozhodnout, zda pohyb zastavit, uhnout nebo změnit dráhu.'),
    p(`Dotyková čidla na těle iCuba · ${icubSkin}`),
  ], shelfCs],
  ['Proč robot potřebuje kůži', 'Upravte stisk i během držení', [
    p('Kamera pomáhá navést ruku k předmětu. Jakmile ho prsty obemknou, místo dotyku může být skryté. Čidla v konečcích prstů mohou měřit tlak a některá poznají i začínající prokluz.'),
    question('Co může regulátor udělat, když předmět začne klouzat?', 'Může trochu zesílit stisk nebo změnit úchop. Křehký předmět přitom nesmí sevřít tak silně, aby ho poškodil.'),
    p(`Rozpoznání začínajícího prokluzu čidlem GelSight · ${gelSight}`),
  ], graspCs],
  ['Spolupráce člověka s robotem', 'Vedení robota dotykem', [
    p('V režimu vedení může regulátor využít tlak na čidla v kůži na paži jako pokyn k pohybu. Při věšení plakátu tak člověk navedl ruku robota podél stěny na správné místo.'),
    question('Proč při reakci na dotyk záleží na tom, co robot právě dělá?', 'V režimu vedení může na dotyk reagovat pohybem podle pokynu. Při automatickém pohybu může po nečekaném dotyku zastavit.'),
    p(`Vedení robota dotykem při společném úkolu · ${touchGuidance}`),
  ], posterCs],
  ['Zpracování dat z kůže', 'Najděte jeden kontakt na každém zasaženém článku', [
    p('Taxel je snímací bod kůže. V pyCubu z taxelů vycházejí paprsky směrem ven, kolmo ke kůži. Tomuto směru říkáme normála. Pro každý článek jsou v <code>activated_skin_points</code> a <code>activated_skin_normals</code> na stejných indexech odpovídající body a normály ve světové soustavě.'),
    p('Seskupte blízké aktivní body <b>na každém článku zvlášť</b>. Můžete propojit body podle vzdálenosti s prahem odpovídajícím rozestupu taxelů. Vyberte souvislý shluk s největším počtem taxelů.'),
    question('Aktivujte oba shluky. Který vyhraje?', 'Shluk A má šest aktivních taxelů, B má tři. Podle indexů shluku A vyberte body i příslušné normály.'),
  ], lab('skin')],
  ['Rychlost úhybu', 'Pohybujte se proti směru normály', [
    p('Jako reprezentativní bod <i>p</i> použijte průměrnou polohu bodů vybraného shluku. Vypočtěte průměr jeho vnějších normál a normalizujte ho na jednotkový vektor <i>n̂</i>. Před dělením ověřte délku vektoru.'),
    eq('<b>v</b><sub>d</sub> = −<i>s</i><b>n̂</b> &nbsp; (rychlost <i>s</i> v m/s)'),
    p('Vnější normála kůže míří k detekované překážce. Opačný směr udává požadovaný úhyb. Rychlost a jakobián vyjádřete ve stejné soustavě.'),
    definitions('cs', [
      ["p", "Průměrná poloha aktivních bodů v metrech ve společné soustavě."],
      ["n̂", "Jednotkový vektor ve směru průměrné vnější normály. Stříška označuje délku 1."],
      ["v<sub>d</sub>, s", "Vektor požadované rychlosti úhybu a její velikost v m/s. Znaménko minus obrací směr normály."],
    ]),
    question('Kterou šipkou se má iCub řídit?', 'Zelenou šipkou úhybu, proti vnější normále. Po obrácení znaménka by končetina mířila k míčku.'),
  ], lab('skin')],
  ['Diferenciální kinematika', 'Jakobián závisí na poloze kloubů', [
    eq('<b>v</b> = J(<b>q</b>) <b>q̇</b> &nbsp; · &nbsp; J<sub>ij</sub> = ∂p<sub>i</sub>/∂q<sub>j</sub>'),
    p('Každý sloupec udává lineární rychlost bodu při pohybu jednoho kloubu rychlostí 1 rad/s. V prostoru má polohový jakobián 3 řádky a jeden sloupec pro každý kloub. Geometrický jakobián má navíc 3 řádky pro úhlovou rychlost.'),
    definitions('cs', [
      ["p, v", "Poloha a lineární rychlost bodu v pevné soustavě."],
      ["q, q̇", "Úhly kloubů a jejich rychlosti v rad/s. Tečka nad symbolem značí derivaci podle času."],
      ["J(q), Jᵢⱼ", "Matice jakobiánu pro aktuální úhly. Prvek i, j udává změnu souřadnice pᵢ na malou změnu úhlu qⱼ při pevných ostatních kloubech. Znak ∂ označuje tuto parciální derivaci."],
    ]),
    question('Natáhněte paži na 0°. Může se její konec pohybovat vodorovně?', 'Otáčení kloubů v této poloze udělí konci paže jen svislou rychlost. Malé ohnutí umožní i vodorovnou složku.'),
  ], lab('arm')],
  ['Inverze a pseudoinverze', 'Vypočtěte rychlosti kloubů', [
    eq('<b>q̇</b> = J<sup>−1</sup><b>v</b><sub>d</sub> &nbsp; nebo &nbsp; <b>q̇</b> = J<sup>+</sup><b>v</b><sub>d</sub>'),
    p('Čtvercový jakobián plné hodnosti dává jediné přesné řešení. Řešte soustavu lineárních rovnic. Mooreova–Penroseova pseudoinverze funguje i pro obdélníkové a singulární matice. Minimalizuje chybu rychlosti a při více řešeních vybírá nejmenší normu kloubových rychlostí.'),
    definitions('cs', [
      ["q̇, v<sub>d</sub>", "Úhlové rychlosti kloubů v rad/s a požadovaná kartézská rychlost úhybu v m/s."],
      ["J⁻¹, J⁺", "Inverze a pseudoinverze matice J, která převádí rychlosti kloubů na rychlost bodu."],
      ["σ", "Singulární hodnota udává rychlost bodu na jednotku kloubové rychlosti v odpovídajícím směru. Nulová hodnota označuje ztracený směr pohybu."],
      ["diag(a, b)", "Matice s a a b na hlavní diagonále a nulami mimo ni."],
    ]),
    p(`Malá nenulová singulární hodnota ${inlineMath('σ')} znamená zesílení ${inlineMath('1/σ')} v daném směru. Blízko singularity tak i pomalý úhyb může vyžadovat vysoké kloubové rychlosti. Pro ${inlineMath('σ = 0')} se daná složka vynechá.`),
  ], sequence([
    `Příklad v jedné poloze s ${inlineMath('J = diag(0,50; 0,02) m/rad')} a požadovanou rychlostí 0,10 m/s v jedné z os.`,
    `Podél první osy je potřeba rychlost ${inlineMath('0,10 / 0,50 = 0,20 rad/s')}.`,
    `Podél druhé osy je potřeba rychlost ${inlineMath('0,10 / 0,02 = 5,00 rad/s')}.`,
  ], 'Dva nezávislé směry ve zjednodušeném jakobiánu')],
  ['Transponovaný jakobián', 'Najděte směr v prostoru kloubů', [
    eq('<b>q̇</b> = α J<sup>T</sup><b>v</b><sub>d</sub> &nbsp; (α &gt; 0)'),
    p(`Transpozice převádí požadovanou rychlost na směr v prostoru kloubů. Výsledná rychlost je ${inlineMath('αJJ<sup>T</sup><b>v</b><sub>d</sub>')}. Její velikost a směr závisí na konfiguraci a zesílení. Ve slabě ovladatelných směrech jsou povely malé.`),
    definitions('cs', [
      ["q̇, v<sub>d</sub>", "Úhlové rychlosti kloubů v rad/s a požadovaná kartézská rychlost úhybu v m/s."],
      ["J, Jᵀ", "Jakobián a jeho transpozice, která zamění řádky a sloupce."],
      ["α", "Kladné zesílení, které určuje velikost povelu pro rychlosti kloubů."],
    ]),
    ask('Při úhlu lokte 60° přepínejte mezi pseudoinverzí a transpozicí. Porovnejte směr a délku šipky výsledné rychlosti.'),
  ], lab('arm')],
  ['Tlumené nejmenší čtverce', 'Omezte rychlosti kloubů za cenu větší chyby', [
    eq('min<sub><b>q̇</b></sub> ‖J<b>q̇</b> − <b>v</b><sub>d</sub>‖² + λ²‖<b>q̇</b>‖²'),
    eq('<b>q̇</b> = J<sup>T</sup>(JJ<sup>T</sup> + λ²I)<sup>−1</sup><b>v</b><sub>d</sub> &nbsp; (λ &gt; 0)'),
    p(`Výraz v závorce použijte jako matici soustavy lineárních rovnic. Zesílení je ${inlineMath('σ/(σ² + λ²)')}. Větší λ může snížit rychlosti kloubů a zároveň zvětšit chybu rychlosti úhybu.`),
    definitions('cs', [
      ["q̇, v<sub>d</sub>", "Úhlové rychlosti kloubů v rad/s a požadovaná kartézská rychlost úhybu v m/s."],
      ["J, Jᵀ, I", "Jakobián, jeho transpozice a jednotková matice (jedničky na diagonále). Exponent −1 značí inverzní matici."],
      ["λ, σ", "Tlumení a singulární hodnota matice J, zde v m/rad. Posuvník λ určuje penalizaci velkých kloubových rychlostí."],
      ["min, ‖…‖", "Hledáme rychlosti kloubů s nejmenším součtem čtverců délek. První délka měří chybu rychlosti, druhá velikost kloubových rychlostí."],
    ]),
    ask('Nastavte loket na 5°. Porovnejte pseudoinverzi s tlumenými nejmenšími čtverci a potom zvyšte λ. Sledujte obě normy.'),
  ], lab('arm-damped')],
  ['Rozhraní cvičení', 'Použijte jakobián zasaženého článku', [
    p('Pomocí <code>self.get_body_part_from_skin_part(skin_part)</code> najděte příslušný řetězec. Zavolejte <code>jac, joints = client.compute_jacobian(chain, end=skin_part)</code>.'),
    p(`První tři řádky udávají lineární rychlost počátku článku. Pro těžiště shluku posunuté o <b>r</b> má každý sloupec tvar ${inlineMath('<b>j</b><sub>v</sub> + <b>j</b><sub>ω</sub> × <b>r</b>')}, vše v soustavě jakobiánu. Rychlost počátku článku je aproximací rychlosti kontaktu.`),
    definitions('cs', [
      ["j<sub>v</sub>, j<sub>ω</sub>", "Lineární a úhlová část sloupce jakobiánu pro jeden kloub."],
      ["r", "Vektor od počátku článku ke kontaktu v metrech. Vektorový součin × udává příspěvek k lineární rychlosti v posunutém bodě."],
    ]),
    p('Ověřte, že počet sloupců odpovídá počtu kloubů. Dodržte pořadí sloupců při předávání rychlostí v rad/s metodě <code>client.move_velocity(joints, rates)</code>.'),
  ], sequence([
    '<code>r_forearm</code> patří do <code>right_arm</code>.',
    '<code>end="r_forearm"</code> nastaví konec řetězce na článek předloktí.',
    'Řetězec paže začíná článkem <code>chest</code>. Před řešením otočte vektor úhybu ze světové soustavy do jeho soustavy.',
  ], 'Příklad kontaktu na paži')],
  ['Souběžné kontakty', 'Odešlete jeden povel pro každý kloub', [
    p('Různé končetiny lze řídit nezávisle. Pokud dva zasažené články sdílejí klouby, sestavte společnou soustavu z řádků obou úloh. Ve sloupcích mimo daný řetězec použijte nuly. Tlumené řešení umožní kompromis mezi protichůdnými požadavky.'),
    p('Před odesláním povelů omezte rychlosti kloubů. Uložte si, které klouby jste řídili v minulém kroku. Klouby, jež už nejsou potřeba, zastavte pomocí <code>client.stop_robot(joints)</code>.'),
  ], sequence([
    'Vyberte jeden shluk na každém aktivním článku.',
    'Vyřešte všechny aktivní úlohy úhybu a odešlete jednu rychlost pro každý zúčastněný kloub.',
    'Zjistěte, které kontakty skončily, a zastavte pouze klouby, jejichž úlohy skončily.',
  ], 'Krok řízení při kontaktu na několika článcích')],
  ['Porovnání metod', 'Ověřte směr, rychlost a zastavení', [
    p(`Začněte s jedním kontaktem. Porovnejte počáteční naměřenou rychlost článku s požadovaným úhybem. Její složka ve směru ${inlineMath('−n̂')}, tedy proti vnější normále, má být kladná. Porovnejte dosaženou rychlost v m/s a nejvyšší kloubovou rychlost v rad/s.`),
    p('Pak spusťte scénář s více končetinami. Ověřte, že každá zasažená končetina reaguje i v okamžiku, kdy na jiné končetině kontakt zanikne.'),
    p(`Metody práce s jakobiánem · ${buss} · ${wampler}`),
  ], clipCs],
  ['Vznik a zánik kontaktu', 'Zrušte jeden kontakt po druhém', [
    p('Každé tlačítko představuje míček zaznamenaný u jiného článku. Čárkovaná čára ukazuje, kde byla končetina před úhybem.'),
    ask('Zapněte obě ruce i nohu. Odstraňte míček u levé ruky. Které povely k úhybu mají zůstat aktivní?'),
    p('Model ukazuje požadovaný pohyb nezávislých končetin. Regulátor musí počítat se společnými klouby a jejich mezemi.'),
  ], lab('retreat')],
  ['Cvičení 4 · Zadání', 'Nechte uhnout každou zasaženou končetinu', [
    p('Přepněte do <b>Normálního režimu</b> Studia a zvolte <b>Příklady &amp; Cvičení → Course Exercises (1–5) → Exercise 4</b>. Doplňte metodu <code>process()</code> třídy <code>RRMC</code> v souboru <code>exercise_4.py</code> a zachovejte tyto názvy. Použijte objekt předaný do <code>RRMC(client)</code>, nechte zapnutou gravitaci a volání <code>update_simulation()</code> přenechte testeru.'),
    p('Na každé zasažené části kůže použijte jeden kontakt z největšího shluku aktivních taxelů (kožních čidel). Pomocí RRMC zadejte rychlosti kloubů tak, aby každá zasažená část uhnula proti normále dotyku.'),
    p('Klikněte na <b>Spustit tester cvičení</b>. Studio přejde mezi čtyřmi scénáři automaticky. Sledujte, zda uhne každá zasažená končetina.'),
    p(`${exerciseBrief(4, 'cs')} · <a href="${exercise}/exercise_4.py">Šablona</a>`),
  ], sequence([
    'Noha',
    'Paže',
    'Noha a paže',
    'Noha a obě paže',
  ], 'Čtyři scénáře k posouzení pohledem')],
];

const kids = [
  ['Exercise 4', 'How does a robot <em>feel</em>?', [
    p('iCub has lots of tiny sensing spots on its skin. They tell the robot where something has come close.'),
    ask('Play the video. Point to a spot where a ball makes the robot move. Was it on a leg or an arm?'),
  ], clipEn],
  ['Artificial skin', 'Which spots sensed something?', [
    p('The coloured dots show skin spots that sense something nearby. The robot can look for a group of neighbouring spots. Each sensing spot is called a taxel.'),
    question('Turn on both groups. Which has more spots?', 'Group A has six and Group B has three. The robot uses the larger group to decide which way to move.'),
  ], lab('skin')],
  ['Skin in the simulator', 'Where does iCub feel the ball?', [
    p('Each dot is one tiny skin sensor. When a sensor detects the ball, its dot turns red.'),
    ask('Select <b>Show contact</b>. Where did the dots turn red? Point to the same spot on your own arm.'),
  ], armEn],
  ['Skin in the simulator', 'Can iCub feel a ball with its leg?', [
    p('This time the ball lands on iCub’s raised leg. The red dots show where the leg felt the ball.'),
    ask('Select <b>Show contact</b> and find the red dots. Which part of the leg would you move if the ball landed there?'),
  ], legEn],
  ['Why robots use skin', 'What if the robot can’t see the bump?', [
    p('Just like you, a robot can touch something that it can’t see. Sensors on its arms or body can tell it where it bumped into something.'),
    ask('Look at the shelf example. Where would you put a sensor to help the robot notice the bump?'),
  ], shelfEn],
  ['Why robots use skin', 'How tightly should a robot hold on?', [
    p('Sensors on a robot’s fingertips can tell when they touch an object. Some can also tell when it starts slipping out of the robot’s grip.'),
    ask('Imagine holding a ripe strawberry. What could happen if you squeezed too hard? What if you held it too loosely?'),
  ], graspEn],
  ['People and robots', 'Can you guide a robot by touch?', [
    p('If a robot is set up to follow your touch, its skin tells it where you are pressing. It can use that signal to move its arm while you work together.'),
    ask('Imagine the robot is helping you hang a poster. How could you show it where to put its hand?'),
  ], posterEn],
  ['Partner activity', 'Take turns being iCub', [
    p('Your skin tells you where you feel a touch. Pretend you’re iCub and use that feeling to decide what to move.'),
    ask('Can you move just the part your partner touched?'),
  ], sequence([
    'One of you plays iCub. The other gently taps iCub’s hand, elbow, or knee.',
    'When you feel the tap, move that part away from your partner’s hand.',
    'Switch roles and try a different spot.',
  ], 'Play with a partner')],
  ['React to several balls', 'Can two limbs dodge at once?', [
    p('Choose an example to place the balls. Select <b>Drop balls</b> and watch where iCub moves when the balls touch it.'),
    ask('Try <b>Leg and arm</b>. Before you drop the balls, point to the parts you think will move. Will both move at once?'),
  ], lab('ball-drop')],
  ['Exercise 4', 'Can two limbs dodge at once?', [
    p('Choose an example to see where the balls start. Select <b>Drop balls</b> to play the simulator recording.'),
    ask('Try <b>Leg and arm</b>. Before you play the clip, point to the parts you think will move. Which one moves first?'),
  ], lab('simulator-drop')],
];

const kidsCs = [
  ['Cvičení 4', 'Jak robot <em>cítí</em>?', [
    p('iCub má na kůži spoustu malých čidel. Ta robotovi prozradí, kde se k němu něco přiblížilo.'),
    ask('Pusť video. Ukaž na místo, kde míček přiměje robota uhnout. Bylo na noze, nebo na ruce?'),
  ], clipCs],
  ['Umělá kůže', 'Která čidla něco zaznamenala?', [
    p('Každému malému čidlu na robotově kůži se říká <b>taxel</b>. Každé čidlo má na obrázku svou tečku. Když čidlo zaznamená míček, jeho tečka se zbarví.'),
    question('Zapni obě skupiny. Která má víc barevných teček?', 'Skupina A má šest barevných teček a skupina B tři. Podle větší skupiny robot pozná, kam má uhnout.'),
  ], lab('skin')],
  ['Kůže v simulátoru', 'Kde iCub ucítí míček?', [
    p('Každá tečka je jedno malé čidlo. Když čidlo zaznamená míček, jeho tečka zčervená.'),
    ask('Klikni na <b>Ukázat dotyk</b>. Kde tečky zčervenaly? Ukaž stejné místo na své ruce.'),
  ], armCs],
  ['Kůže v simulátoru', 'Ucítí iCub míček i na noze?', [
    p('Tentokrát míček dopadl na zvednutou nohu. Červené tečky ukazují, kde ho iCub ucítil.'),
    ask('Klikni na <b>Ukázat dotyk</b> a najdi červené tečky. Kterou částí nohy bys uhnul, kdyby tam míček dopadl tobě?'),
  ], legCs],
  ['Proč robot potřebuje kůži', 'Co když robot nevidí, do čeho narazil?', [
    p('Stejně jako ty se robot může dotknout něčeho, co nevidí. Čidla na rukou a těle mu prozradí, kde do něčeho narazil.'),
    ask('Podívej se na příklad s policí. Kam bys dal čidlo, aby robot náraz poznal?'),
  ], shelfCs],
  ['Proč robot potřebuje kůži', 'Jak pevně má robot držet?', [
    p('Čidla na konečcích prstů robotovi řeknou, kdy se dotkl předmětu. Některá poznají i to, že mu předmět začíná klouzat z ruky.'),
    ask('Představ si, že držíš zralou jahodu. Co se stane, když ji stiskneš moc silně? A co když ji budeš držet příliš volně?'),
  ], graspCs],
  ['Lidé a roboti', 'Dá se robot vést dotykem?', [
    p('Robot se dá nastavit tak, aby se nechal vést dotykem. Čidla v kůži mu prozradí, kde na něj tlačíš. Podle toho může pohnout rukou a pomoct ti s úkolem.'),
    ask('Představ si, že ti robot pomáhá pověsit plakát. Jak mu ukážeš, kam má položit ruku?'),
  ], posterCs],
  ['Hra ve dvojici', 'Zahrajte si na iCuba', [
    p('Díky kůži poznáš, kde se tě někdo dotkl. Zkus podle doteku poznat, čím máš uhnout, jako to dělá iCub.'),
    ask('Dokážeš uhnout jen tou částí těla, které se spoluhráč dotkl?'),
  ], sequence([
    'Jeden z vás hraje iCuba. Druhý se ho lehce dotkne na ruce, na lokti nebo na koleni.',
    'Jakmile ucítíš dotek, uhni touto částí těla od spoluhráčovy ruky.',
    'Vyměňte si role a zkuste se dotknout jiného místa.',
  ], 'Jak se hraje')],
  ['Reakce na více míčků', 'Můžou uhnout dvě končetiny najednou?', [
    p('Vyber si pokus. Tlačítkem <b>Pustit míčky</b> je nech spadnout a sleduj, jak iCub uhne, když se ho dotknou.'),
    ask('Podívej se, kde je míček, než začne padat. Která končetina podle tebe uhne a kterým směrem?'),
  ], lab('ball-drop')],
  ['Cvičení 4', 'Můžou uhnout dvě končetiny najednou?', [
    p('Vyber si pokus a podívej se, kde jsou míčky na začátku. Tlačítkem <b>Pustit míčky</b> spustíš záznam ze simulátoru.'),
    ask('Podívej se, kde je míček, než začne padat. Která končetina podle tebe uhne a kterým směrem?'),
  ], lab('simulator-drop')],
];

buildDeck(import.meta.url, {
  number: 4,
  title: { en: 'Reactive Control and Robotic Skins', cs: 'Reaktivní řízení a robotická kůže' },
  stylesheet: 'reactive.css',
  en: { university, kids: kids },
  cs: { university: universityCs, kids: kidsCs },
});
