// Plays a recorded trial in the flat. The numbers in the panel come from the recording and from the measured trials, not from here.
import { Viewer } from './viewer.js'
import { TEXT } from './text.js'

const $ = (id) => document.getElementById(id), stage = $('stage')
let lang = localStorage.getItem('flatbot-lang') || ((navigator.languages || []).some((l) => l.startsWith('pl')) ? 'pl' : 'en'), t = TEXT[lang], scene, tape, results, speed = 2, paused = false, at = 0, failure = '', shown = '', seen = -1

const label = (s) => { const n = +s.match(/^grasp, try (\d+)/)?.[1]; return n > 1 ? t.again(n) : n ? t.step.grasp : t.step[s] ?? s }
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`, number = (v, n = 1) => v.toLocaleString(lang, { maximumFractionDigits: n })
function translate() {
  t = TEXT[lang]; document.documentElement.lang = lang; document.title = t.page; for (const e of document.querySelectorAll('[data-t]')) e.textContent = t[e.dataset.t]
  for (const e of document.querySelectorAll('[data-label]')) e.setAttribute('aria-label', t[e.dataset.label]); $('lang').textContent = lang === 'pl' ? 'EN' : 'PL'; $('lang').setAttribute('aria-label', lang === 'pl' ? 'Switch to English' : 'Przełącz na polski'); $('scene').setAttribute('aria-label', t.scene); if (failure) $('loadingText').textContent = t[failure]
  shown = ''; if (tape) { $('result').textContent = t.result({ ...results.with_riser, raise: tape.raise }) + ' ' + t.stock(results.stock); $('film').href = `media/film-${lang}.mp4`; $('lost').textContent = `${number(tape.lost_cm)} cm, ${number(tape.lost_deg)}°`; list(); report() }
}
const fail = (key) => { failure = key; stage.classList.add('failed', 'waiting'); $('loadingText').textContent = t[key] }

function list() { $('plan').replaceChildren(...tape.log.map(([s, name]) => { const li = document.createElement('li'), b = document.createElement('button'); b.type = 'button'; b.textContent = label(name); b.addEventListener('click', () => { at = s }); li.append(b); return li })) }
function look() {
  const k = (tape.looks ?? []).findLastIndex((l) => l.at <= at); $('saw').hidden = k < 0; if (k < 0 || k === seen) return
  seen = k; const l = tape.looks[k]; $('picture').setAttribute('href', 'flat/tapes/' + l.file); $('points').replaceChildren(...l.points.map(([x, y]) => { const c = document.createElementNS('http://www.w3.org/2000/svg', 'circle'); c.setAttribute('cx', x); c.setAttribute('cy', y); c.setAttribute('r', 5); return c }))
}
function report() {
  look()
  const k = tape.log.findLastIndex(([s]) => s <= at + 0.01), key = k + lang; if (shown !== key) { shown = key; $('status').textContent = label(tape.log[Math.max(0, k)][1]); [...$('plan').children].forEach((li, i) => (i === k ? li.setAttribute('aria-current', 'step') : li.removeAttribute('aria-current'))) }
  $('clock').textContent = clock(at); $('grip').textContent = `${Math.round(scene.grip * 100)}%`; if (document.activeElement !== $('bar2') || !$('bar2').matches(':active')) $('bar2').value = at; $('bar2').setAttribute('aria-valuetext', clock(at))
}

const press = (selector, on) => document.querySelectorAll(selector).forEach((b) => b.setAttribute('aria-pressed', String(on(b))))
function setSpeed(v) { speed = v; press('[data-speed]', (b) => +b.dataset.speed === v) }
function setPaused(v) { paused = v; $('pause').setAttribute('aria-pressed', String(v)) }
function setView(v) { scene.setView(v); press('[data-view]', (b) => b.dataset.view === v); stage.dataset.view = v }

function wire() {
  document.querySelectorAll('button[data-view]').forEach((b) => b.addEventListener('click', () => setView(b.dataset.view))); document.querySelectorAll('[data-speed]').forEach((b) => b.addEventListener('click', () => setSpeed(+b.dataset.speed)))
  $('pause').addEventListener('click', () => setPaused(!paused)); $('bar2').max = tape.frames.at(-1)[0]; $('bar2').addEventListener('input', (e) => { at = +e.target.value })
  $('scene').addEventListener('keydown', (e) => { const d = { ArrowLeft: [-0.12, 0], ArrowRight: [0.12, 0], ArrowUp: [0, -0.08], ArrowDown: [0, 0.08] }[e.key]; if (d && scene.view !== 'eye') { e.preventDefault(); scene.turn(...d) } })
}

let last = 0
function frame(now) {
  const dt = Math.min(0.1, (now - last) / 1000 || 0), end = tape.frames.at(-1)[0]; last = now; if (!paused) { at += dt * speed; if (at > end + 4 * speed) at = 0 }
  at = paused ? Math.min(at, end) : at; scene.seek(at); scene.show(); report()
}

async function main() {
  stage.classList.add('waiting'); translate(); $('lang').addEventListener('click', () => { lang = lang === 'pl' ? 'en' : 'pl'; localStorage.setItem('flatbot-lang', lang); translate() })
  try { scene = new Viewer($('scene'), stage) } catch (e) { console.error(e); return fail('noWebgl') }
  try {
    const read = async (f) => { const r = await fetch('flat/' + f); if (!r.ok) throw new Error(f + ': ' + r.status); return r.json() }, [rec, res] = await Promise.all(['tapes/carry.json', 'scores.json'].map(read))
    tape = rec; results = res; await scene.load(tape); $('bar').style.transform = 'scaleX(1)'
  } catch (e) { console.error(e); tape = null; return fail('failed') }
  wire(); scene.seek(0); translate(); stage.classList.remove('waiting'); stage.classList.add('ready'); setView('whole'); scene.gl.setAnimationLoop(frame)
}
main()
