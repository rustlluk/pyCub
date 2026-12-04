import { execFileSync } from 'node:child_process';
import { copyFileSync, cpSync, mkdirSync, mkdtempSync, readdirSync, readFileSync,
  rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const source = fileURLToPath(new URL('./', import.meta.url));
const repo = resolve(source, '..', '..');
const archive = 'pycub-presentations.zip';

export function packagePresentations(destination) {
  const temporary = mkdtempSync(join(tmpdir(), 'pycub-presentations-'));
  const output = join(temporary, 'presentations');
  mkdirSync(output);

  try {
    for (const file of ['index.html', 'library.css', 'library.js', 'theme.css', 'theme.js', 'fullscreen.js']) {
      copyFileSync(join(source, file), join(output, file));
    }
    copyFileSync(join(repo, 'LICENSE'), join(output, 'LICENSE'));

    const lessons = readdirSync(source, { withFileTypes: true })
      .filter(entry => entry.isDirectory() && /^\d{2}-/.test(entry.name));
    for (const { name } of lessons) {
      const target = join(output, name);
      mkdirSync(target);
      cpSync(join(source, name, 'assets'), join(target, 'assets'), { recursive: true });

      for (const file of readdirSync(join(source, name))) {
        const input = join(source, name, file);
        if (/^(?:index|kids)(?:-cs)?\.html$/.test(file)) {
          const html = readFileSync(input, 'utf8')
            // Handbook assignments link to the public manual in the distributed decks.
            .replaceAll('href="../../../docs/handbook/', 'href="https://rustlluk.github.io/pyCub/handbook/')
            .replace(/href="\.\.\/\.\.\/\.\.\/(exercises\/exercise_\d+\/[\w-]+\.py)"/g, (_, exercise) => {
              const copy = join(output, exercise);
              mkdirSync(dirname(copy), { recursive: true });
              copyFileSync(join(repo, exercise), copy);
              return `href="../${exercise}"`;
            });
          writeFileSync(join(target, file), html);
        } else if (/\.(?:css|js)$/.test(file)) {
          copyFileSync(input, join(target, file));
        }
      }
    }

    execFileSync('zip', ['-q', '-r', join(temporary, archive), '.'], {
      cwd: output,
      stdio: 'inherit',
    });
    copyFileSync(join(temporary, archive), join(output, archive));
    // The website copy has the archive alongside it.
    const library = join(output, 'index.html');
    writeFileSync(library, readFileSync(library, 'utf8').replace('id="download" hidden', 'id="download"'));
    // Replace the generated directory so removed pages and assets disappear on rebuild.
    rmSync(destination, { recursive: true, force: true });
    cpSync(output, destination, { recursive: true });
  } finally {
    rmSync(temporary, { recursive: true, force: true });
  }
}
