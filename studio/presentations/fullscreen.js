{
  const root = document.documentElement;
  const button = document.getElementById('fullscreen');
  const status = document.querySelector('.view-status');
  const library = document.body.hasAttribute('data-presentation-library');
  const libraryRoot = new URL('./', document.currentScript.src);
  const frameName = 'pycub-presentation-fullscreen';
  const embedded = window.parent !== window && window.name === frameName;

  function updateLabel() {
    const active = embedded || Boolean(document.fullscreenElement);
    button.textContent = root.lang === 'cs'
      ? (active ? 'Ukončit celou obrazovku' : 'Celá obrazovka')
      : (active ? 'Exit fullscreen' : 'Fullscreen');
    status.hidden = true;
  }

  document.addEventListener('presentation-languagechange', updateLabel);

  if (embedded) {
    const reportLocation = () => window.parent.postMessage({
      type: 'pycub-presentation-location',
      href: location.href,
    }, '*');
    reportLocation();
    window.addEventListener('hashchange', reportLocation);
    document.addEventListener('presentation-languagechange', reportLocation);
    button.hidden = false;
    updateLabel();
    button.onclick = () => window.parent.postMessage({ type: 'pycub-presentation-exit' }, '*');
  } else if (document.fullscreenEnabled && root.requestFullscreen) {
    let frame;
    let displayedUrl;
    const page = document.querySelectorAll('body > header, body > main, body > footer');

    async function toggleFullscreen() {
      status.hidden = true;
      try {
        if (document.fullscreenElement) await document.exitFullscreen();
        else await root.requestFullscreen();
      } catch {
        status.textContent = root.lang === 'cs'
          ? 'Prohlížeč nepovolil změnu režimu celé obrazovky.'
          : 'The browser could not change fullscreen mode.';
        status.hidden = false;
      }
    }

    button.hidden = false;
    updateLabel();
    button.onclick = toggleFullscreen;
    document.addEventListener('fullscreenchange', () => {
      const active = Boolean(document.fullscreenElement);
      updateLabel();
      if (!active && frame) {
        frame.remove();
        frame = undefined;
        for (const section of page) section.inert = false;
        if (displayedUrl !== location.href) location.assign(displayedUrl);
        else button.focus();
      }
    });

    document.addEventListener('click', event => {
      const link = event.target.closest(library ? '.audience-links a' : 'a.brand, a.language');
      if (!link || frame || !document.fullscreenElement || event.defaultPrevented || event.button !== 0 ||
          event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return;

      // The fullscreen element stays in this document while the frame navigates.
      event.preventDefault();
      displayedUrl = link.href;
      frame = document.createElement('iframe');
      frame.name = frameName;
      frame.title = root.lang === 'cs' ? 'Prezentace pyCub' : 'pyCub presentations';
      frame.style.cssText = 'position:fixed;inset:0;width:100%;height:100%;border:0;z-index:10';
      frame.src = displayedUrl;
      for (const video of document.querySelectorAll('video')) video.pause();
      for (const section of page) section.inert = true;
      document.body.append(frame);
      frame.focus();
    });

    window.addEventListener('message', event => {
      // Local file URLs have an opaque origin. Accept messages only from our frame.
      if (!frame || event.source !== frame.contentWindow) return;
      const { type, href } = event.data ?? {};
      if (type === 'pycub-presentation-exit' && document.fullscreenElement) {
        toggleFullscreen();
      } else if (type === 'pycub-presentation-location' && typeof href === 'string' &&
          href.startsWith(libraryRoot.href)) {
        const path = href.slice(libraryRoot.href.length);
        if (/^(?:index\.html|\d\d-[\w-]+\/(?:(?:index|kids)(?:-cs)?(?:\.html)?)?)?(?:\?lang=cs)?(?:#slide-\d+)?$/.test(path)) {
          displayedUrl = href;
        }
      }
    });
  }
}
