# pyCub presentation authoring

These instructions apply throughout `studio/presentations/`. The slides are offline teaching material for pyCub Studio. Open `index.html` in a browser to choose a lesson, audience, and language.

## Architecture and editing

- Keep each lesson in a numbered folder such as `02-topic/`, with its HTML pages, styles, scripts, and `assets/`. Add the lesson and its edition links to the hand-edited library at `studio/presentations/index.html`.
- Use `01-push-the-ball/` as the working example. Its four entry points are `index.html` and `index-cs.html` for university students and `kids.html` and `kids-cs.html` for children. Keep media and scripts local so the deck opens from disk without a server or CDN.
- Edit slides in the lesson's `build.mjs`. Presentation 1 also uses `control-slides.mjs` for joint-control practice and `kid-programming.mjs` for Scratch and Python. Each slide has a topic, heading, array of HTML content blocks, and one visual. Use one paragraph, exercise prompt, equation, or disclosure per block. The shared `build-deck.mjs` emits two-space-indented HTML and preserves whitespace inside `pre` blocks.
- Use the shared `01-push-the-ball/deck.css` for responsive and print layouts and `01-push-the-ball/deck.js` for hash and keyboard navigation. Keep interactive diagrams in each lesson's `labs.js`. Use the shared `question` helper for click-to-reveal answers and `axis` to highlight coordinate axes. Keep paired English and Czech slides in the same order within each audience so switching languages opens the corresponding `#slide-N`.
- Keep every line in each lesson’s `build.mjs` and `labs.js` at 120 characters or fewer, including prose, MathML and SVG. Wrap prose at word boundaries, keep complete expressions together, and give repeated formulas descriptive names. Store slides in presentation order so an author can find the slide they want to edit.
- Regenerate each edited lesson’s HTML. To rebuild all five lessons, run this from the repository root.

```sh
for build in studio/presentations/0*/build.mjs; do node "$build" || exit 1; done
```

## Visual style and teaching

- Use the Studio palette in `theme.css` for text, panels, and controls, and the deck-specific variables in `deck.css` for slide callouts. Keep the large serif headings, system sans-serif body text, and small monospace captions. Children’s activity prompts use the amber callout. Use the shared template and script for the localized theme and fullscreen controls.
- For a Python example used as the slide visual, wrap `pythonBlock(source)` in `<figure class="photo snippet">` and add a localized `<figcaption>`. The shared deck styles provide the code panel, syntax highlighting, spacing, and caption; see `02-smooth-movements/build.mjs`. For inline examples in the text column, use `pythonBlock` directly.
- Keep each slide focused on one idea or action. Put the explanation on the left and a single photo, clip, chart, or interactive diagram on the right. Let the visual stack below the text on phones. Use captions for context and localized alt text for what learners should notice.
- Match the teaching style of the other presentations. Start a new concept with a question or a concrete example. Ask learners to predict or observe before revealing the answer, and use the shared question style in both languages.
- Write for someone reading alone. Explain unfamiliar terms and acronyms when they first appear, using plain language and an example from the slide. Give children a short explanation in the activity itself when a term is needed to follow it.
- Use `<b>` sparingly for the key term in a definition, including definitions in reveal answers. Emphasize the corresponding term in English and Czech.
- Include the publication year in square brackets in every visible citation label, for example `Li et al. [2020]` or `Dex-Net 2.0 [2017]`. Use the year of the cited work and link to that work in both languages.
- Define every symbol, index, and unfamiliar operator used in an equation, plot, or control. Give the relevant units, frame, and sign convention. Keep definitions on the slide or readily available where the notation is used, including when a symbol changes meaning. Use the shared `definitions(lang, entries)` disclosure for longer explanations and localize it in both editions. The disclosure must work by keyboard, mouse, and touch.
- Use `inlineMath(...)` for the whole inline expression, including dimensions, numeric examples, and indexed quantities in paragraphs, lists, and definitions. For example, write `inlineMath('3 × <var>n</var>')` for a matrix size and `inlineMath('<var>q</var><sub>1</sub> + <var>q</var><sub>2</sub>')` for a sum. Use `<var>` for individual variables, `axis('x')` for axis names, and `<sub>` and `<sup>` for indices and powers. Mark bold upright vectors with `<var class="vector">`. See the diagonal slide in [Smooth Movements](02-smooth-movements/build.mjs) and the friction slide in [Grasping](05-grasping/build.mjs) for examples.
- Pass each row of a display equation as a MathML fragment to `equation(...)`. Reserve code styling for commands, identifiers in code, and snippets. After regeneration, check the notation in both languages, including lists and open definitions.
- Apply the same math styling inside reveal answers and live lab readouts, including compound units such as `inlineMath('m<sup>2</sup>/(rad·s)')`. When an answer includes a display equation, pass it after the answer text as a separate block in `question(prompt, answer, equation(...))`.
- Give children short tasks with an action and something to observe. For Studio practice, name the mode, panel, and button as they appear in that language, and explicitly ask learners to switch to Studio. Point to built-in programs and let learners build or modify their own Scratch and Python work. Keep downloads and finished solutions out of the children’s decks and screenshots.
- Check that children's activities use commands exposed by the Kid API. If the full exercise requires Normal Mode, name the difference and give the children a related activity they can run in Kid mode.
- Use Normal Mode for university exercises. Give measurable targets and units, label assumptions in simplified models, and check sample commands against the actual API and exercise world.

## Screenshots, plots, and video

Use the project’s Python environment with pyCub and the relevant Studio dependencies available. Run these commands from the repository root with that environment active. The scripts use temporary settings and cache directories for capture.

| What to make | Command | How it works |
| --- | --- | --- |
| Simulator stills | `python studio/presentations/01-push-the-ball/capture.py scene` | Renders 1040 × 840 PNGs with PyBullet TinyRenderer in the real Exercise 1 world. Adapt the world, camera eye, and target for another lesson. Frame the robot, object, and relevant contact area. |
| Studio launcher | `python studio/presentations/01-push-the-ball/capture.py studio` | Opens the real launcher in the light theme and captures both languages with Qt. |
| Studio controls and programming panels | `python studio/presentations/01-push-the-ball/controls.py buttons` | Grabs native widgets at 3× scale and renders the real Blockly toolbox in Qt WebEngine. Crop to the controls the instructions mention. For children’s programming slides, show the toolbox, transfer button, or template selector with the solution outside the frame. Link to the full PNG when small labels need a closer look. |
| Measured motion chart | `python studio/presentations/01-push-the-ball/controls.py plot` | Runs two real simulator trials and plots the measured joint angle with Matplotlib. Label units, test conditions, and legends in both languages. |
| Simulator video and poster | `python studio/presentations/01-push-the-ball/record.py` | Runs the public Cartesian push in the exercise world, checks robot-ball contact and displacement, and renders sampled states with TinyRenderer. FFmpeg with `libx264` encodes a local H.264 MP4 and the script saves the first frame as a JPEG poster. |

For a new video, adapt `record.py` to the new world and validate the event the clip is meant to show. Use stable framing for the important action. The existing clip samples at 60 fps and encodes at 30 fps for half-speed playback. Match the slide caption to the actual playback speed. Inspect the clip through the important movement and embed it with native controls, a poster, and a localized accessible name.

Store reproducible capture scripts beside each deck and their finished media under its `assets/`. Use language-neutral filenames for shared simulator media and language suffixes for localized UI captures and charts.

## Verify the deck

Run the local Qt WebEngine smoke check after generating the slides. Each lesson’s check opens its four editions from disk. Check that the full slide and footer fit at 100% zoom with disclosures closed, both at 1920 × 1080 and at 1920 × 960 to allow room for browser controls. Keep the main activity visible and put supporting explanations in localized questions or definitions. Expanded answers and stacked phone layouts may scroll vertically. The checks also exercise navigation, media and representative labs at laptop and mobile sizes. If the number of slides changes, update the expected edition counts in `check.py`.

```sh
for check in studio/presentations/0*/check.py; do python "$check" || exit 1; done
```

Preview the slides you changed in both languages. Check that screenshots match the current Studio labels and videos show the intended action. Verify readability at projector and phone widths in both themes with definitions and answers open. Try entering and leaving fullscreen and check that navigation and labs still work. Qt WebEngine requires local interprocess sockets even when it runs offscreen.
