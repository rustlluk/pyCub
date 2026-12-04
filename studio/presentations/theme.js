{
  const root = document.documentElement;
  const themeKey = 'dark_mode';
  const systemTheme = window.matchMedia('(prefers-color-scheme: dark)');
  let button;

  function setTheme(dark) {
    root.dataset.theme = dark ? 'dark' : 'light';
    button?.setAttribute('aria-pressed', String(dark));
  }

  function readTheme() {
    if (window.pycubStudioTheme) {
      setTheme(window.pycubStudioTheme === 'dark');
      return;
    }
    let saved;
    try {
      saved = localStorage.getItem(themeKey);
      if (saved === null && location.protocol === 'file:') {
        const previous = localStorage.getItem('pycub-presentation-theme');
        if (previous !== null) saved = String(previous === 'dark');
      }
    } catch {
      // Storage can be blocked for local files.
    }
    setTheme(saved == null ? systemTheme.matches : saved === 'true');
  }

  readTheme();
  window.addEventListener('pageshow', event => { if (event.persisted) readTheme(); });
  window.addEventListener('storage', event => { if (event.key === themeKey) readTheme(); });
  systemTheme.addEventListener('change', readTheme);
  window.addEventListener('pycub-studio-theme', readTheme);
  document.addEventListener('DOMContentLoaded', () => {
    button = document.getElementById('theme');
    button.setAttribute('aria-pressed', String(root.dataset.theme === 'dark'));
    button.hidden = Boolean(window.pycubStudioTheme);
    button.onclick = () => {
      const dark = root.dataset.theme !== 'dark';
      setTheme(dark);
      try {
        localStorage.setItem(themeKey, String(dark));
      } catch {
        // The theme still works for the open page.
      }
    };
  });
}
