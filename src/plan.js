// The drawing as data: a room, the things in it, and what the simulation reads from them. Metres; x to the right, y away from you.
// A thing lies at x, y (its near left corner) and takes up w (left to right) by d (near to far). `turn` is where its back is: 0 far, 1 left, 2 near, 3 right.
export const KINDS = {
  table: { w: 0.8, d: 1.4, h: 0.75, one: true, color: '#c08a55', look: 'wood' }, island: { w: 1.8, d: 0.6, h: 0.9, one: true, color: '#eceae4', look: 'stone' }, robot: { w: 0.5, d: 0.5, one: true },
  wall: { w: 1.5, d: 0.1, h: 2.6, color: '#e9e2d6', look: 'paint' }, cabinet: { w: 0.8, d: 0.4, h: 0.9, z: 0, color: '#5f7f8d', look: 'paint' }, chair: { w: 0.44, d: 0.46, h: 0.85, turns: true, color: '#c99a63', look: 'wood' },
  sofa: { w: 2, d: 0.9, h: 0.8, turns: true, color: '#8fb59a', look: 'cloth' }, shelf: { w: 0.8, d: 0.35, h: 0.7, z: 1.45, color: '#c08a55', look: 'wood' }, box: { w: 0.4, d: 0.4, h: 0.5, z: 0, color: '#c96a3b', look: 'paint' }
}
export const HIGH = 2.6, THICK = 0.1, MOST = 80
const r = (v, k = 1000) => Math.round(v * k) / k, clamp = (v, a, b) => Math.min(b, Math.max(a, v)), num = (v, a, b, or) => Number.isFinite(+v) && v !== null && v !== '' ? r(clamp(+v, a, b)) : or

/** A thing with every number in range; anything unknown is dropped. */
export function tidy(it, room) {
  const K = KINDS[it?.kind]; if (!K) return null
  const o = { kind: it.kind, x: num(it.x, -1, room.w + 1, 0), y: num(it.y, -1, room.d + 1, 0), w: num(it.w, 0.03, 12, K.w), d: num(it.d, 0.03, 12, K.d) }
  if (K.h) o.h = num(it.h, 0.02, 3, K.h); if (K.z !== undefined) o.z = num(it.z, 0, 2.6, K.z); if (K.turns || it.kind === 'robot') o.turn = mod4(Math.round(num(it.turn, -99, 99, 0)))
  if (it.kind === 'table' || it.kind === 'island') { const L = it.kind === 'table' ? o.d : o.w; o.at = num(it.at, 0, L, r(L / 2)) } if (it.kind === 'robot') { o.w = K.w; o.d = K.d } return o
}
const mod4 = (a) => ((a % 4) + 4) % 4
export function clean(p) {
  const room = { w: num(p?.room?.w, 1.5, 20, 5.5), d: num(p?.room?.d, 1.5, 20, 5) }, seen = new Set(), items = []
  for (const it of (Array.isArray(p?.items) ? p.items : []).slice(0, MOST)) { const o = tidy(it, room); if (!o || (KINDS[o.kind].one && seen.has(o.kind))) continue; seen.add(o.kind); items.push(o) }
  for (const k of ['table', 'island', 'robot']) if (!seen.has(k)) items.push(tidy({ kind: k, ...EXAMPLE.items.find((i) => i.kind === k) }, room))
  return { room, items, raise: num(p?.raise, 0, 0.3, 0.13) }
}

/** The solid parts of one thing: [x0, x1, y0, y1, z0, z1]. */
export function solids(it) {
  const { x, y, w, d, h, z = 0 } = it, out = [], add = (a, b, c, e, f, g) => out.push([a, b, c, e, f, g].map((v) => r(v))), legs = (top, t, inset = 0.02) => { for (const a of [x + inset, x + w - inset - t]) for (const b of [y + inset, y + d - inset - t]) add(a, a + t, b, b + t, 0, top) }
  const back = (t, lo, hi) => [() => add(x, x + w, y + d - t, y + d, lo, hi), () => add(x, x + t, y, y + d, lo, hi), () => add(x, x + w, y, y + t, lo, hi), () => add(x + w - t, x + w, y, y + d, lo, hi)][it.turn]()
  if (it.kind === 'robot') return []
  if (it.kind === 'table') { add(x, x + w, y, y + d, h - 0.04, h); legs(h - 0.04, 0.05) }
  else if (it.kind === 'chair') { const s = Math.min(0.45, h); add(x, x + w, y, y + d, s - 0.03, s); legs(s - 0.03, 0.035, 0.01); if (h > s) back(0.03, s, h) }
  else if (it.kind === 'sofa') { add(x, x + w, y, y + d, 0.05, Math.min(0.42, h)); if (h > 0.42) back(Math.min(0.22, w, d), 0.42, h) }
  else add(x, x + w, y, y + d, z, z + h)
  return out
}
export const walls = ({ w, d }) => [[0, w, -THICK, 0, 0, HIGH], [0, w, d, d + THICK, 0, HIGH], [-THICK, 0, 0, d, 0, HIGH], [w, w + THICK, 0, d, 0, HIGH]].map((b) => b.map((v) => r(v)))
export const find = (p, kind) => p.items.find((i) => i.kind === kind)
export const heading = (turn) => [Math.PI / 2, Math.PI, -Math.PI / 2, 0][turn]          // the robot's turn is where it looks: far, left, near, right

/** The contents of place.json and boxes.json. The drawing itself goes along, so that the page can open the file again. */
export function files(p) {
  const T = find(p, 'table'), I = find(p, 'island'), R = find(p, 'robot')
  const place = { table: { edge_x: T.x, y: r(T.y + T.at), height: T.h, top: [T.x, r(T.x + T.w), T.y, r(T.y + T.d), T.h] }, island: { edge_y: I.y, x: r(I.x + I.at), height: I.h, top: [I.x, r(I.x + I.w), I.y, r(I.y + I.d), I.h] }, start: [r(R.x + R.w / 2), r(R.y + R.d / 2), heading(R.turn)], boxes: 'boxes.json', plan: p }
  return { place, boxes: [...walls(p.room), ...p.items.flatMap(solids)] }
}

/** What can be told without planning a route: the simulation puts the mug up to 12 cm to either side, and needs somewhere to put it down. */
export function simple(p) {
  const T = find(p, 'table'), I = find(p, 'island'), bad = []
  if (T.at < 0.17 || T.d - T.at < 0.17 || T.w < 0.24) bad.push('tableSmall'); if (I.at < 0.2 || I.w - I.at < 0.2 || I.d < 0.2) bad.push('islandSmall')
  if (p.items.some((i) => i.x < -1e-6 || i.y < -1e-6 || i.x + i.w > p.room.w + 1e-6 || i.y + i.d > p.room.d + 1e-6)) bad.push('outside'); return bad
}

/** The whole flat a quarter turn to the left. */
export function spin(p) {
  const D = p.room.d, items = p.items.map((i) => { const o = { ...i, x: r(D - i.y - i.d), y: i.x, w: i.d, d: i.w }; if (i.turn !== undefined) o.turn = mod4(i.turn + 1); if (i.at !== undefined) o.at = r((i.kind === 'table' ? o.d : o.w) / 2); return o })
  return { ...p, room: { w: D, d: p.room.w }, items }
}

export const EXAMPLE = { room: { w: 5.5, d: 5 }, raise: 0.13, items: [
  { kind: 'table', x: 4, y: 2.3, w: 0.8, d: 1.4, h: 0.75, at: 0.7 }, { kind: 'island', x: 0.8, y: 4.2, w: 1.8, d: 0.6, h: 0.9, at: 0.8 }, { kind: 'robot', x: 1.95, y: 0.75, turn: 0 },
  { kind: 'chair', x: 4.95, y: 2.75, turn: 3 }, { kind: 'cabinet', x: 0, y: 1.4, w: 0.4, d: 1.6, h: 0.9 }, { kind: 'sofa', x: 3.2, y: 0.1, w: 1.9, d: 0.9, h: 0.8, turn: 2 }, { kind: 'shelf', x: 0.8, y: 4.65, w: 1.8, d: 0.35, h: 0.7, z: 1.45 }] }
export const EMPTY = { room: { w: 5, d: 4 }, raise: 0.13, items: [{ kind: 'table', x: 3.4, y: 1.2, w: 0.8, d: 1.4, h: 0.75, at: 0.7 }, { kind: 'island', x: 0.4, y: 3.3, w: 1.8, d: 0.6, h: 0.9, at: 0.9 }, { kind: 'robot', x: 1.2, y: 0.6, turn: 0 }] }
