# pyCub presentations

Open [the presentation library](index.html) in a browser and choose a lesson and audience. Use the language switch to show the library in English or Czech. The slides, interactive diagrams, and videos load directly from disk.

Use **Dark mode** to change the theme in the library or a deck. Use **Fullscreen** for presenting. In fullscreen, select **pyCub Studio** in a deck to return to the library and choose another lesson. Press **Esc** to exit. Open **Terms and notation** wherever it appears for definitions of the slide’s vocabulary and symbols.

On the Studio website, open **Presentations** and select **Download ZIP** in the **Offline presentations** card. Extract the archive and open its `index.html`. The archive contains all editions, local media, interactive diagrams, and the exercise files linked from the slides. Handbook and research links open their public pages.

The website assembles the ZIP from the generated decks using the `adm-zip` Node.js package. It runs when `npm run dev` starts and near the end of `npm run build`. The production ZIP is written to `studio/website/dist/presentations/pycub-presentations.zip`. Preview and download requests serve the archive already on disk.

In the desktop app, choose **Presentations** next to **Handbook** in the main window. The same button is available inside the Handbook viewer. The presentations use the Studio app’s language and theme when they open. The handbook assignments and exercise files also open from the bundled course materials. Use the main window’s **Fullscreen** button or **F11** to fill the screen. Press **Esc** or **F11** to return to the previous window size.

## Which files to edit

| What you want to change | File to edit |
| --- | --- |
| A slide's title, text, question, answer, or visual | The lesson's `build.mjs`. For Presentation 1, check `control-slides.mjs` for the student and children's joint-control practice and `kid-programming.mjs` for the Scratch and Python activities. |
| An interactive diagram, its labels, or its controls | The lesson's `labs.js`. Look for the name passed to the slide's `lab(...)` helper. |
| A lesson-specific layout, such as a plot's size | The lesson's stylesheet where it has one. The `stylesheet` option in its `build.mjs` names the file. |
| Inline code, questions, typography, or layout across all lessons | [Shared deck.css](01-push-the-ball/deck.css), used by all five lessons. |
| Slide navigation, keyboard shortcuts, or video pause on slide change | [Shared deck.js](01-push-the-ball/deck.js). |
| Theme switching in the library and decks, or the palette shared with the Studio website | [theme.js](theme.js) and [theme.css](theme.css). |
| Fullscreen in the library and decks | [fullscreen.js](fullscreen.js). |
| The HTML shell, edition links, or shared question and definition markup | [build-deck.mjs](build-deck.mjs), called by every lesson's generator. |
| Lesson cards, thumbnails, and links in the library | [studio/presentations/index.html](index.html), which is edited by hand. |
| Screenshots, recordings, or poster frames | The capture source listed under [Media](#media) and the lesson's `assets/` directory. Edit the caption and accessible description in the slide source. |

Inside a lesson folder, `index.html`, `index-cs.html`, `kids.html`, and `kids-cs.html` are **generated**. The first pair is for older learners and the second for younger learners. Generate them again after editing the source.

## Edit, generate, and check a lesson

1. Open the lesson's `build.mjs` and search for the heading you see on the slide. In Presentation 1, look in the two activity modules if the heading is missing from the main file.
2. Edit the English and Czech slides for that audience. Keep their order and number aligned so switching languages opens the matching slide. The student and children's decks can have different lengths and teach the same idea in different ways.
3. Generate the HTML from the repository root with Node.js. The generators use Node's built-in modules.
4. Open the generated deck from disk. Check the slide in both languages at projector and phone widths. Try the diagrams, videos, and answer reveals on the slides you changed.
5. Run the lesson's smoke check with the project's Studio Python environment. If you added or removed slides, update the expected edition counts in `check.py`. Some checks also count media or questions or assert the behavior of particular labs.

For example, to work on Smooth Movements:

```sh
node studio/presentations/02-smooth-movements/build.mjs
python studio/presentations/02-smooth-movements/check.py
```

A slide source entry contains the topic, the heading, an array of body blocks, and one visual. Here is a small example using helpers available in Smooth Movements:

```js
[
  'Cartesian path',
  'How do you draw a diagonal?',
  [
    paragraph('Move the same fraction of each offset at every point.'),
    question('Why move both axes together?', 'Moving one axis at a time draws an L.'),
  ],
  lab('line'),
]
```

Use a `<code>` element for a command or API name in a sentence and `<pre><code>` for a multi-line snippet. Use `<var>` for individual variables, `axis('x')` for axes, and `inlineMath('<var>q</var><sub>1</sub> + <var>q</var><sub>2</sub>')` for short expressions. Use the same notation in `definitions(lang, [[label, explanation], ...])`. Pass each row of a display equation as a MathML fragment to `equation(...)`. Use the `vector` class on inline `<var>` and display `<mi mathvariant="normal">` elements for bold upright vectors. Use `−` for subtraction and negative values, `×` for explicit multiplication, and `⋅` for the dot product. Keep decimal separators local to the edition.

The shared `question(text, answer)` helper displays the question and reveals its answer when clicked or activated with the keyboard. Use a short activity instruction for an open-ended task, such as inventing a Scratch program. See [AGENTS.md](AGENTS.md) for teaching, layout, and capture guidance.

If you change `build-deck.mjs`, regenerate all five lessons. If you change the shared browser CSS or JavaScript, the existing HTML loads the change directly. Preview the decks that use it.

```sh
for builder in studio/presentations/[0-9][0-9]-*/build.mjs; do
  node "$builder" || exit
done
```

The Python checks open decks in offscreen Qt WebEngine and need the Studio Qt dependencies and access to local browser process sockets. They check navigation and layout at desktop and mobile widths and exercise representative controls. For a changed video, also play through the event itself and check that motion, plot, captions, and playback speed agree.

## How the files are organized

| Lesson | Slide sources | What belongs with this lesson |
| --- | --- | --- |
| [01 · Push the Ball](01-push-the-ball/index.html) | `build.mjs`, `control-slides.mjs`, `kid-programming.mjs` | Arm motion and feedback labs, a top-down ball push, Studio captures, and simulator footage |
| [02 · Smooth Movements](02-smooth-movements/index.html) | `build.mjs` | Playback and scrubbing for Cartesian paths, timing, and preemption, with measured simulator comparisons |
| [03 · Gaze Control](03-gaze-control/index.html) | `build.mjs` | Aiming and camera field-of-view labs, a shared-attention illustration, left-eye view, simulator challenge, and gaze demo |
| [04 · Reactive Control and Robotic Skins](04-reactive-control/index.html) | `build.mjs` | Skin activation stills, simultaneous retreat and Jacobian labs, and simulator demos |
| [05 · Grasping](05-grasping/index.html) | `build.mjs` | Friction, wrench space, hand posture, and lift labs, with the grasping demo and eye-view crop |

Presentation 1 has separate activity modules because its joint-control and programming sections can be edited as units. In the other lessons, keeping both languages and both audiences in one source makes it easy to compare nearby sections and find the corresponding slide. Split out a section when it becomes a coherent block you often edit on its own. Creating a file for every slide or audience would add more places to look.

The HTML shell used to be repeated in all five generators. They now call `build-deck.mjs`, so a change to navigation markup, locale links, or slide structure only needs one edit. Each lesson still chooses its own content, labs, extra stylesheet, and media. These differ in purpose and tend to change independently. The repeated Qt startup and navigation assertions are a reasonable next candidate for reuse if the checks need to change together. Keep assertions about specific lab behavior with the lesson.

## Media

Run capture commands from the repository root with the Studio Python environment active. Simulator recordings use pyCub and Pillow, and the measured elbow chart uses Matplotlib. The examples below use FFmpeg for encoding or extracting frames.

### Push the Ball

```sh
python studio/presentations/01-push-the-ball/capture.py scene
python studio/presentations/01-push-the-ball/capture.py studio
python studio/presentations/01-push-the-ball/controls.py buttons
python studio/presentations/01-push-the-ball/controls.py plot
python studio/presentations/01-push-the-ball/record.py
```

`scene` renders simulator photos and `studio` captures the launcher in both languages. `buttons` captures the Kid GUI, Scratch, and Kid Programming panels. `plot` measures two elbow moves. `record.py` runs the Cartesian ball push, verifies contact and displacement, and saves an MP4 and poster. The clip plays at half speed.

### Smooth Movements

```sh
python studio/presentations/02-smooth-movements/record.py
python studio/presentations/02-smooth-movements/compare.py endpoint-vs-waypoints
python studio/presentations/02-smooth-movements/compare.py waypoint-stops
python studio/presentations/02-smooth-movements/compare.py circle-waypoints
```

`record.py` captures the diagonal line with its speed plot, the circle, and the mid-motion goal change. Use `--clip cartesian-line`, `--clip cartesian-circle`, or `--clip preemption` to refresh just one. `compare.py` captures the two measured runs in each comparison. These scripts generate a 1440 × 960 MP4, WebM, and JPEG poster for each clip. Both audiences use the same half-speed footage.

### Gaze Control and Grasping

```sh
python studio/presentations/03-gaze-control/capture.py
python studio/presentations/03-gaze-control/record.py
```

The gaze capture script updates the English and Czech Head panel images and the Exercise 3 left-eye view. The recorder rolls the ball sideways and checks how closely the head follows it. It captures the Studio OpenGL viewport and saves an MP4, WebM, and JPEG poster. Use a graphical session, or prefix the recording command with `xvfb-run -a` on Linux.

Grasping uses a 960 × 540 Studio simulator recording with a left-eye inset, played at 30 fps and twice the simulation speed.
To record a new candidate, pass your Exercise 5 solution file and a separate output path to
`05-grasping/record-preview.py` using `--solution` and `--output`. After reviewing the clip,
copy the approved MP4 and regenerate its companion media.

```sh
assets=studio/presentations/05-grasping/assets
cp previews/presentation-5-grasp.mp4 "$assets/exercise-5.mp4"
ffmpeg -y -i "$assets/exercise-5.mp4" -an -c:v libvpx-vp9 -b:v 0 -crf 30 -pix_fmt yuv420p "$assets/exercise-5.webm"
ffmpeg -y -i "$assets/exercise-5.mp4" -frames:v 1 -q:v 3 "$assets/exercise-5.jpg"
ffmpeg -y -ss 2 -i "$assets/exercise-5.mp4" -vf "crop=192:144:24:24" -frames:v 1 -q:v 2 "$assets/eye-view.jpg"
```

### Reactive Control and Robotic Skins

```sh
python studio/presentations/04-reactive-control/record.py
python studio/presentations/04-reactive-control/record.py --skin-activation
python studio/presentations/04-reactive-control/record.py --grasp-still
```

The recorder runs all four exercise worlds with a short, skin-triggered retreat for each ball and captures the Studio OpenGL viewport. It checks that each ball is sensed and that each limb visibly retreats before replacing the MP4, WebM, and poster. Use a graphical session, or prefix the command with `xvfb-run -a` on Linux.

### Library previews

The library loops four-second excerpts from the simulator clips. It uses the corresponding posters when reduced motion is enabled. Run from the repository root to regenerate the GIFs.

```sh
while read -r lesson clip start crop_position; do
  assets="studio/presentations/$lesson/assets"
  ffmpeg -nostdin -y -ss "$start" -t 4 -i "$assets/$clip.mp4" \
    -filter_complex_threads 1 \
    -filter_complex "fps=10,scale=448:-2:flags=lanczos,crop=448:252:0:(ih-oh)*$crop_position,split[frames][colors];[colors]palettegen=max_colors=96[palette];[frames][palette]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" \
    -loop 0 "$assets/library-preview.gif" || break
done <<'EOF'
01-push-the-ball exercise-1 0 0.5
02-smooth-movements cartesian-circle 1 0.5
03-gaze-control exercise-3 0 0.5
04-reactive-control exercise-4 0.35 0.5
05-grasping exercise-5 2.5 0
EOF
```

## Add a lesson

Create a numbered sibling folder with a `build.mjs` that calls `buildDeck` and supplies the student and children's slides for both languages. Use Smooth Movements as an example. Keep the lesson's local diagrams in `labs.js` and its images, posters, and videos in `assets/`. Add the four edition links to the hand-edited [presentation library](index.html). Generate the pages and verify each edition from disk.
