// Format notation in live labs. All markup comes from the local lesson sources.
function inlineMath(expression) {
  return `<span class="inline-math">${expression}</span>`;
}

const slides = [...document.querySelectorAll('.slide')];
const previous = document.getElementById('previous');
const next = document.getElementById('next');
let current;
function show() {
  const requested = Number(location.hash.match(/^#slide-(\d+)$/)?.[1]) || 1;
  current = Math.max(0, Math.min(slides.length - 1, requested - 1));
  slides.forEach((slide, i) => { slide.hidden = i !== current; });
  document.querySelector('.counter').textContent = `${document.documentElement.lang === 'cs' ? 'Snímek' : 'Slide'} ${current + 1} / ${slides.length}`;
  document.querySelector('.track i').style.width = (100 * (current + 1) / slides.length) + '%';
  previous.disabled = current === 0;
  next.disabled = current === slides.length - 1;
  const languageLink = document.querySelector(".language");
  languageLink.hash = "slide-" + (current + 1);
  for (const video of document.querySelectorAll(".slide[hidden] video")) video.pause();
  window.scrollTo(0, 0);
}
function go(index) {
  if (index >= 0 && index < slides.length) location.hash = 'slide-' + (index + 1);
}
previous.onclick = () => go(current - 1);
next.onclick = () => go(current + 1);
window.addEventListener('hashchange', show);
document.addEventListener('keydown', event => {
  if (event.target.matches('input, select, textarea') || event.altKey || event.ctrlKey || event.metaKey) return;
  const index = { ArrowLeft: current - 1, ArrowRight: current + 1, Home: 0, End: slides.length - 1 }[event.key];
  if (index !== undefined) { event.preventDefault(); go(index); }
});
show();
