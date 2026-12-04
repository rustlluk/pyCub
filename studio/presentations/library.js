{
  const root = document.documentElement;
  const language = document.getElementById('language');
  const studioHome = document.getElementById('studio-home');
  const online = ['http:', 'https:'].includes(location.protocol);
  const translated = document.querySelectorAll('[data-locale]');

  function setLanguage(lang) {
    root.lang = lang;
    for (const element of translated) element.hidden = element.dataset.locale !== lang;
    document.title = `${lang === 'cs' ? 'Prezentace' : 'Presentations'} | pyCub Studio`;
    language.lang = lang === 'cs' ? 'en' : 'cs';
    language.textContent = lang === 'cs' ? 'English' : 'Čeština';
    if (online) studioHome.href = lang === 'cs' ? '../cs/' : '../';
  }

  const url = new URL(location.href);
  setLanguage(url.searchParams.get('lang') === 'cs' ? 'cs' : 'en');
  language.hidden = false;
  language.onclick = () => {
    setLanguage(language.lang);
    if (root.lang === 'cs') url.searchParams.set('lang', 'cs');
    else url.searchParams.delete('lang');
    history.replaceState(null, '', url.href);
    document.dispatchEvent(new Event('presentation-languagechange'));
  };
}
