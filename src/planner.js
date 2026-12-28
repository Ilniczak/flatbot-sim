// Draw a flat, see at once whether the robot fits and reaches, and take the two files the simulation needs.
import { EMPTY, EXAMPLE, KINDS, MOST, clean, files, find, heading, simple, spin, tidy } from './plan.js'
import { TEXT } from './planner-text.js'

const $ = (id) => document.getElementById(id), svg = $('plan'), NS = 'http://www.w3.org/2000/svg', KEY = 'flatbot-plan', r = (v) => Math.round(v * 1000) / 1000
const store = { get: (k) => { try { return localStorage.getItem(k) } catch { return null } }, set: (k, v) => { try { localStorage.setItem(k, v) } catch { /* private window: the plan lasts as long as the page */ } } }
let lang = store.get('flatbot-lang') || ((navigator.languages || []).some((l) => l.startsWith('pl')) ? 'pl' : 'en'), t = TEXT[lang], plan, chosen = -1, drawing = false, past = [], future = [], model = null, found = null, turn = 0
try { plan = clean(JSON.parse(store.get(KEY)) ?? EXAMPLE) } catch { plan = clean(EXAMPLE) }

const el = (tag, at = {}, ...kids) => { const e = document.createElementNS(NS, tag); for (const [k, v] of Object.entries(at)) e.setAttribute(k, v); e.append(...kids); return e }
const cm = (v) => String(Math.round(v * 1000) / 10).replace('.', lang === 'pl' ? ',' : '.'), Y = (y) => plan.room.d - y          // the plan is drawn with far at the top

// ---- changing the plan -----------------------------------------------------------------------------------------------
const snap = () => JSON.stringify(plan)
let before = null
function begin() { before ??= snap() }
function end() { if (before !== null && before !== snap()) { past.push(before); if (past.length > 200) past.shift(); future = [] } before = null; store.set(KEY, snap()); buttons() }
function change(f) { begin(); f(); end(); show() }
function step(from, to) { if (!from.length) return; to.push(snap()); plan = JSON.parse(from.pop()); chosen = Math.min(chosen, plan.items.length - 1); store.set(KEY, snap()); show(); buttons() }
function set(i, v) { plan.items[i] = tidy({ ...plan.items[i], ...v }, plan.room) }
function select(i, focus) { if (i !== chosen) { chosen = i; draw(); panel() } if (focus) svg.querySelector(`[data-i="${i}"]`)?.focus({ preventScroll: true }) }
function wallMode(on) { drawing = on; svg.classList.toggle('wall', on); $('add').querySelector('[data-kind=wall]').setAttribute('aria-pressed', on); tip() }

function add(kind) {
  if (kind === 'wall') return wallMode(!drawing); wallMode(false); if (plan.items.length >= MOST) return say(t.full)
  const K = KINDS[kind], { w, d } = plan.room; change(() => { const k = plan.items.length % 5 * 0.15; plan.items.push(tidy({ kind, x: Math.max(0, w / 2 - K.w / 2 + k), y: Math.max(0, d / 2 - K.d / 2 + k), turn: 0 }, plan.room)); chosen = plan.items.length - 1 })
}
const only = () => chosen >= 0 && KINDS[plan.items[chosen].kind].one
function drop() { if (chosen < 0 || only()) return; change(() => { plan.items.splice(chosen, 1); chosen = -1 }) }
function copy() { if (chosen < 0 || only()) return; if (plan.items.length >= MOST) return say(t.full); change(() => { const k = plan.items[chosen]; plan.items.push(tidy({ ...k, x: k.x + 0.2, y: k.y - 0.2 }, plan.room)); chosen = plan.items.length - 1 }) }
function turnOne() { const k = plan.items[chosen]; if (!k || k.at !== undefined) return; change(() => set(chosen, { x: r(k.x + (k.w - k.d) / 2), y: r(k.y + (k.d - k.w) / 2), w: k.d, d: k.w, turn: (k.turn ?? 0) + 1 })) }

// ---- the plan from above ---------------------------------------------------------------------------------------------
const label = (it) => t.short[it.kind] ?? t.kind[it.kind]
function thing(it, i) {
  const { x, y, w, d } = it, K = KINDS[it.kind], g = el('g', { class: 'thing' + (i === chosen ? ' on' : ''), 'data-i': i, tabindex: 0, role: 'button', 'aria-label': `${t.kind[it.kind]}, ${cm(w)} × ${cm(d)} cm`, 'aria-pressed': i === chosen })
  if (it.kind === 'robot') { const c = [x + w / 2, Y(y + d / 2)], a = -heading(it.turn) * 180 / Math.PI; g.append(el('g', { transform: `translate(${c}) rotate(${a})` }, el('rect', { class: 'body', x: -0.19, y: -0.25, width: 0.44, height: 0.5, rx: 0.04, fill: '#2f8f78' }), el('path', { d: 'M.18 0L-.03 .12V-.12Z', fill: '#eef4ee' }))); return g }
  g.append(el('rect', { class: 'body' + ((it.z ?? 0) >= 1 ? ' high' : ''), x, y: Y(y + d), width: w, height: d, fill: K.color }))
  if (K.turns) { const b = it.kind === 'sofa' ? Math.min(0.22, w, d) : 0.05, q = [[x, y + d - b, w, b], [x, y, b, d], [x, y, w, b], [x + w - b, y, b, d]][it.turn]; g.append(el('rect', { class: 'back', x: q[0], y: Y(q[1] + q[3]), width: q[2], height: q[3] })) }
  const name = label(it), up = d > w * 1.3, long = up ? d : w, size = Math.min(0.2, long * 1.7 / name.length, (up ? w : d) * 0.7)
  if (size * scale() > 9) g.append(el('text', { 'font-size': size, style: `font-size:${size}px`, transform: `translate(${x + w / 2} ${Y(y + d / 2)}) rotate(${up ? -90 : 0})` }, name)); return g
}
const scale = () => svg.getScreenCTM()?.a || 80, touch = () => Math.min(0.3, 20 / scale())                       // a finger needs about 40 pixels
function overlay() {
  const out = [], T = find(plan, 'table'), I = find(plan, 'island')
  if (found && !found.error) {
    found.legs.forEach((l, k) => l.way && out.push(el('polyline', { class: 'way' + (k ? ' two' : ''), points: l.way.map((p) => `${p[0]},${Y(p[1])}`).join(' ') })))
    const seen = new Set(); for (const p of found.poses) { if (p.name === 'start' && p.ok) continue; if (p.name === 'table' && p.ok && seen.has('table')) continue; seen.add(p.name); const front = p.shape === 'working' ? 0.175 : 0.25; out.push(el('rect', { class: 'stand' + (p.ok ? '' : ' bad'), x: -0.19, y: -0.25, width: 0.19 + front, height: 0.5, transform: `translate(${p.p[0]} ${Y(p.p[1])}) rotate(${-p.p[2] * 180 / Math.PI})` })) }
  }
  for (const [k, x, y] of [['table', T.x + 0.1, T.y + T.at], ['island', I.x + I.at, I.y + 0.1]]) out.push(el('circle', { class: 'stop', 'data-stop': k, cx: x, cy: Y(y), r: 0.075 }), el('circle', { class: 'near', 'data-stop': k, cx: x, cy: Y(y), r: touch() }))
  const c = plan.items[chosen]
  if (c) {
    const mx = c.x + c.w / 2, my = c.y + c.d / 2, { w, d } = plan.room, far = (x0, y0, x1, y1) => { const v = Math.hypot(x1 - x0, y1 - y0); if (v < 0.12) return; out.push(el('g', { class: 'far' }, el('line', { x1: x0, y1: Y(y0), x2: x1, y2: Y(y1) }), el('text', { x: (x0 + x1) / 2, y: Y((y0 + y1) / 2), style: 'font-size:.16px' }, cm(v)))) }
    far(0, my, c.x, my); far(c.x + c.w, my, w, my); far(mx, 0, mx, c.y); far(mx, c.y + c.d, mx, d); if (c.kind !== 'robot') out.push(el('circle', { class: 'grip', 'data-grip': 1, cx: c.x + c.w, cy: Y(c.y + c.d), r: 0.07 }), el('circle', { class: 'near', 'data-grip': 1, cx: c.x + c.w, cy: Y(c.y + c.d), r: touch() }))
  }
  return out
}
function draw() {
  const { w, d } = plan.room, held = document.activeElement?.closest?.('[data-i]')?.dataset.i, m = 0.3; if (!hold) svg.setAttribute('viewBox', `${-m} ${-m} ${w + 2 * m} ${d + 2 * m + 0.35}`)
  let grid = ''; for (let x = 0.5; x < w; x += 0.5) grid += `M${x} 0V${d}`; for (let y = 0.5; y < d; y += 0.5) grid += `M0 ${d - y}H${w}`
  const order = plan.items.map((it, i) => [it, i]).sort(([a], [b]) => ((a.z ?? 0) >= 1) - ((b.z ?? 0) >= 1))
  svg.replaceChildren(el('rect', { class: 'shell', x: -0.1, y: -0.1, width: w + 0.2, height: d + 0.2 }), el('rect', { class: 'floor', width: w, height: d }), el('path', { class: 'grid', d: grid }), ...order.map(([it, i]) => thing(it, i)), ...overlay())
  if (held !== undefined) svg.querySelector(`[data-i="${held}"]`)?.focus({ preventScroll: true })
}

// Dragging: a thing, its corner, the dot where the robot stops, or a new wall.
let hold = null
const at = (e) => { const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse()); return [p.x, plan.room.d - p.y] }, five = (v) => Math.round(v * 20) / 20
svg.addEventListener('pointerdown', (e) => {
  if (e.button || hold) return; const p = at(e), g = e.target.closest('[data-i]'), s = e.target.dataset.stop
  if (drawing) hold = { wall: p.map(five) }; else if (e.target.dataset.grip) hold = { grip: chosen }; else if (s) { select(plan.items.findIndex((i) => i.kind === s)); hold = { stop: chosen } } else if (g) { const i = +g.dataset.i, it = plan.items[i]; select(i, true); hold = { move: i, off: [p[0] - it.x, p[1] - it.y] } } else return select(-1)
  hold.id = e.pointerId; e.preventDefault(); begin(); try { svg.setPointerCapture(e.pointerId) } catch { /* a made-up pointer */ }
})
svg.addEventListener('pointermove', (e) => {
  if (!hold || e.pointerId !== hold.id) return; const [x, y] = at(e), { w, d } = plan.room, into = (v, size, room) => Math.max(0, Math.min(room - size, five(v)))
  if (hold.wall) { const [a, b] = hold.wall, wide = Math.abs(x - a) >= Math.abs(y - b), [u, v] = [Math.max(0, Math.min(w, five(x))), Math.max(0, Math.min(d, five(y)))]; hold.box = wide ? { x: Math.min(a, u), y: b - 0.05, w: Math.abs(u - a), d: 0.1 } : { x: a - 0.05, y: Math.min(b, v), w: 0.1, d: Math.abs(v - b) }; draw(); const q = hold.box; svg.append(el('rect', { class: 'draft', x: q.x, y: Y(q.y + q.d), width: q.w, height: q.d })); return }
  if (hold.move !== undefined) { const it = plan.items[hold.move]; set(hold.move, { x: into(x - hold.off[0], it.w, w), y: into(y - hold.off[1], it.d, d) }) }
  else if (hold.grip !== undefined) { const it = plan.items[hold.grip], min = it.kind === 'wall' ? 0.05 : 0.1; set(hold.grip, { w: Math.max(min, five(Math.min(w, x) - it.x)), d: Math.max(min, five(Math.min(d, y) - it.y)) }) }
  else { const it = plan.items[hold.stop]; set(hold.stop, { at: five(it.kind === 'table' ? y - it.y : x - it.x) }) }
  show(true)
})
const release = (e) => {
  if (!hold || e.pointerId !== hold.id) return; const q = hold.box, wall = !!hold.wall; hold = null
  if (wall) { if (q && Math.max(q.w, q.d) >= 0.2 && plan.items.length < MOST) { plan.items.push(tidy({ kind: 'wall', ...q, x: r(Math.max(0, Math.min(plan.room.w - q.w, q.x))), y: r(Math.max(0, Math.min(plan.room.d - q.d, q.y))) }, plan.room)); chosen = plan.items.length - 1 } wallMode(false) }
  end(); show()
}
svg.addEventListener('pointerup', release); svg.addEventListener('pointercancel', release)
svg.addEventListener('focusin', (e) => { const g = e.target.closest('[data-i]'); if (g && !hold) select(+g.dataset.i, true) })
svg.addEventListener('keydown', (e) => {
  if (chosen < 0 || e.ctrlKey || e.metaKey || e.altKey) return; const k = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key], it = plan.items[chosen], s = e.shiftKey ? 0.01 : 0.05
  if (k) { e.preventDefault(); change(() => set(chosen, { x: r(Math.max(0, Math.min(plan.room.w - it.w, it.x + k[0] * s))), y: r(Math.max(0, Math.min(plan.room.d - it.d, it.y + k[1] * s))) })) } else if (e.key === 'Delete' || e.key === 'Backspace') { e.preventDefault(); drop() } else if (e.key === 'Escape') select(-1)
})
addEventListener('keydown', (e) => { if (e.key === 'Escape' && drawing) wallMode(false); if (!(e.ctrlKey || e.metaKey) || e.target.closest('input:not([type=range])')) return; const k = e.key.toLowerCase(); if (k === 'z' && !e.shiftKey) { e.preventDefault(); step(past, future) } else if (k === 'y' || (k === 'z' && e.shiftKey)) { e.preventDefault(); step(future, past) } })

// ---- the panel -------------------------------------------------------------------------------------------------------
function buttons() { $('undo').disabled = !past.length; $('redo').disabled = !future.length }
function say(s) { $('said').textContent = s }
function tip() { $('tip').textContent = drawing ? t.tipWall : chosen >= 0 && matchMedia('(hover: hover)').matches ? t.tipThing : t.tip }
const read = (input) => { const v = parseFloat(input.value.replace(',', '.')) / 100; return Number.isFinite(v) ? v : null }
function number(input, get, put) { input.addEventListener('change', () => { const v = read(input); if (v !== null) change(() => put(v)); input.value = cm(get()) }); input.addEventListener('keydown', (e) => { const d = { ArrowUp: 1, ArrowDown: -1 }[e.key], v = read(input); if (d && v !== null) { e.preventDefault(); change(() => put(v + d * (e.shiftKey ? 0.1 : 0.01))); input.value = cm(get()) } }) }
let shown = ''
function panel() {
  const it = plan.items[chosen]; tip(); $('chosen').hidden = !it; for (const [id, k] of [['roomW', 'w'], ['roomD', 'd']]) if (document.activeElement !== $(id)) $(id).value = cm(plan.room[k])
  $('raise').value = Math.round(plan.raise * 100); $('raised').textContent = `${Math.round(plan.raise * 100)} cm`; $('command').textContent = `FLATBOT_PLACE=${t.folder}/place.json .venv/bin/python sim/evaluate.py --trials 20 --raise-arms ${plan.raise}`
  if (!it) { shown = ''; return }
  $('name').textContent = t.kind[it.kind]; $('about').textContent = t.about[it.kind] ?? ''; $('turn').hidden = it.at !== undefined; $('copy').hidden = $('drop').hidden = only()
  const keys = ['x', 'y', ...(it.kind === 'robot' ? [] : ['w', 'd', 'h'])]; if (it.z !== undefined) keys.push('z'); if (it.at !== undefined) keys.push('at'); const id = chosen + it.kind + lang
  if (shown !== id) { shown = id; const n = chosen; $('fields').replaceChildren(...keys.map((k) => { const l = document.createElement('label'), s = document.createElement('span'), i = document.createElement('input'); s.textContent = k === 'at' ? t.field.at[it.kind] : t.field[k]; i.id = 'f-' + k; i.inputMode = 'decimal'; number(i, () => plan.items[n][k], (v) => set(n, { [k]: v })); l.append(s, i); return l })) }
  for (const k of keys) if (document.activeElement !== $('f-' + k)) $('f-' + k).value = cm(it[k])
}
function verdict() {
  const rows = simple(plan).map((k) => ['bad', t.bad[k]])
  if (!found) { $('answer').textContent = t.wait; $('checks').replaceChildren(); return } if (found.error) { $('answer').textContent = t.error; $('checks').replaceChildren(); return }
  const put = (k, ok, tight) => rows.push(ok ? tight ? ['care', t.tight[k]] : ['ok', t.ok[k]] : ['bad', t.bad[k]]), fine = (n) => found.poses.filter((p) => p.name === n).every((p) => p.ok)
  put('start', fine('start')); put('way0', found.legs[0].way, found.legs[0].margin < 0.05); put('table', fine('table')); put('way1', found.legs[1].way, found.legs[1].margin < 0.05); put('island', fine('island')); put('reach', found.spare >= 0, found.spare < 0.02)
  rows.sort((a, b) => 'bco'.indexOf(a[0][0]) - 'bco'.indexOf(b[0][0])); $('answer').textContent = rows[0][0] === 'bad' ? t.no : rows[0][0] === 'care' ? t.care : t.yes
  $('checks').replaceChildren(...rows.map(([c, s]) => { const li = document.createElement('li'); li.className = c; li.textContent = s; return li })); if (rows[0][0] !== 'bad') { const p = document.createElement('li'); p.className = 'note'; p.textContent = t.note; $('checks').append(p) }
  $('raiseHint').textContent = found.raise ? t.raise(...found.raise.map((v) => Math.round(v * 100)), plan.raise > 0) : t.noRaise
}

// ---- the sums run aside, always for the latest plan ----------------------------------------------------------------------
const worker = new Worker(new URL('./rules.js', import.meta.url), { type: 'module' }); let busy = false, stale = false, timer = 0
function ask() { if (busy) { stale = true; return } busy = true; stale = false; const f = files(plan); worker.postMessage({ n: ++turn, place: f.place, boxes: f.boxes, raise: plan.raise }) }
worker.onmessage = ({ data }) => { busy = false; if (stale) return ask(); found = data; if (data.error) console.error(data.error); draw(); verdict() }
worker.onerror = () => { found = { error: 'worker' }; verdict() }

function show(moving) { draw(); panel(); model?.show(plan); clearTimeout(timer); timer = setTimeout(ask, moving ? 60 : 0) }

function translate() {
  t = TEXT[lang]; document.documentElement.lang = lang; document.title = 'Will it carry? ' + t.title; for (const e of document.querySelectorAll('[data-t]')) e.textContent = t[e.dataset.t]; for (const e of document.querySelectorAll('[data-label]')) e.setAttribute('aria-label', t[e.dataset.label])
  $('guide').href = 'https://github.com/Ilniczak/will-it-carry/blob/main/' + t.readme; $('lang').textContent = t.other; $('lang').setAttribute('aria-label', t.language); $('raise').setAttribute('aria-label', t.arms); if (!$('noModel').hidden) $('noModel').textContent = t[$('noModel').dataset.key]
  $('add').replaceChildren(...['wall', 'cabinet', 'chair', 'sofa', 'shelf', 'box'].map((k) => { const b = document.createElement('button'); b.type = 'button'; b.dataset.kind = k; b.textContent = t.kind[k]; if (k === 'wall') b.setAttribute('aria-pressed', drawing); b.addEventListener('click', () => add(k)); return b })); shown = ''; say(''); draw(); panel(); verdict()
}
function save(name, data) { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([data], { type: 'application/json' })); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000); say(t.saved(name)) }
const lines = (list) => '[\n ' + list.map((b) => JSON.stringify(b)).join(',\n ') + '\n]\n'

$('undo').addEventListener('click', () => step(past, future)); $('redo').addEventListener('click', () => step(future, past)); $('spin').addEventListener('click', () => change(() => (plan = spin(plan))))
$('lang').addEventListener('click', () => { lang = lang === 'pl' ? 'en' : 'pl'; store.set('flatbot-lang', lang); translate() })
number($('roomW'), () => plan.room.w, (v) => (plan = clean({ ...plan, room: { ...plan.room, w: v } }))); number($('roomD'), () => plan.room.d, (v) => (plan = clean({ ...plan, room: { ...plan.room, d: v } })))
$('turn').addEventListener('click', turnOne); $('copy').addEventListener('click', copy); $('drop').addEventListener('click', drop)
$('raise').addEventListener('input', (e) => { begin(); plan.raise = +e.target.value / 100; show(true) }); $('raise').addEventListener('change', end)
$('savePlace').addEventListener('click', () => save('place.json', JSON.stringify(files(plan).place, null, 1) + '\n')); $('saveBoxes').addEventListener('click', () => save('boxes.json', lines(files(plan).boxes)))
$('copyCommand').addEventListener('click', async () => { try { await navigator.clipboard.writeText($('command').textContent); $('copyCommand').textContent = t.copied; setTimeout(() => ($('copyCommand').textContent = t.copyCommand), 1500) } catch { getSelection().selectAllChildren($('command')) } })
$('fresh').addEventListener('click', () => change(() => { plan = clean(EMPTY); chosen = -1 })); $('example').addEventListener('click', () => change(() => { plan = clean(EXAMPLE); chosen = -1 }))
$('open').addEventListener('change', async (e) => { const f = e.target.files[0]; e.target.value = ''; if (!f) return; try { const p = JSON.parse(await f.text()).plan; if (!p?.room || !Array.isArray(p.items)) throw 0; change(() => { plan = clean(p); chosen = -1 }); say(t.opened) } catch { say(t.wrong) } })

translate(); buttons(); ask()
const lost = (key, e) => { console.error(e); const p = $('noModel'); p.dataset.key = key; p.textContent = t[key]; p.hidden = false }
try {
  const { Model } = await import('./planner3d.js'); model = new Model($('scene'), $('model')); model.show(plan)
  $('scene').addEventListener('keydown', (e) => { const d = { ArrowLeft: [-0.12, 0], ArrowRight: [0.12, 0], ArrowUp: [0, -0.08], ArrowDown: [0, 0.08] }[e.key]; if (d) { e.preventDefault(); model.turn(...d) } })
  try { const q = await fetch('flat/tapes/carry.json'); if (!q.ok) throw new Error(q.status); await model.load(await q.json()) } catch (e) { lost('noRobot', e) }
} catch (e) { model = null; lost('noModel', e) }
