// Can the robot get there, and does its arm reach? The same sums as sim/ways.py and sim/arm.py + choose_slope in sim/task.py,
// so the planner says what the simulation will say. tools/check-rules.mjs prints them for comparison. Runs as a worker in the page.
const CELL = 0.02, STEP = 0.05, TURNS = 8, FAR = 25
export const MARGINS = [0.08, 0.05, 0.035, 0.02], FRONT = 0.175, FOOT = [0.09, 0.11, 0.7815], ASIDE = 0.03
const even = (v) => { const f = Math.floor(v), d = v - f; return d < 0.5 ? f : d > 0.5 ? f + 1 : f % 2 ? f + 1 : f }          // rounds like Python
const mod = (a, n) => ((a % n) + n) % n

export class Ways {
  constructor(boxes, robot, higher = 0) {
    this.shapes = robot; const b = boxes.filter((k) => k[4] < robot.height + higher && k[5] > robot.ground), low = (i) => Math.min(...b.map((k) => k[i])), high = (i) => Math.max(...b.map((k) => k[i]))
    this.x0 = low(0) - 0.3; this.y0 = low(2) - 0.3; const nx = this.nx = Math.trunc((high(1) + 0.3 - this.x0) / CELL) + 1, ny = this.ny = Math.trunc((high(3) + 0.3 - this.y0) / CELL) + 1, full = this.full = new Uint8Array(nx * ny)
    const cell = (v, o, e) => Math.floor((v - o) / CELL + e)
    for (const k of b) { const i0 = Math.max(0, cell(k[0], this.x0, 1e-6)), i1 = Math.min(nx - 1, cell(k[1], this.x0, -1e-6)), j1 = Math.min(ny - 1, cell(k[3], this.y0, -1e-6)); for (let j = Math.max(0, cell(k[2], this.y0, 1e-6)); j <= j1; j++) for (let i = i0; i <= i1; i++) full[j * nx + i] = 1 }
    this.gap = this._gap(); this.dots = {}
  }

  // Metres from every cell to the nearest full one, or a large number when nothing is within half a metre.
  _gap() {
    const { nx, ny, full } = this, side = new Float64Array(nx * ny).fill(1e6), out = new Float64Array(nx * ny)
    for (let j = 0; j < ny; j++) { let last = -1e9; const r = j * nx; for (let i = 0; i < nx; i++) { if (full[r + i]) last = i; if (i - last <= FAR) side[r + i] = i - last } last = 1e9; for (let i = nx - 1; i >= 0; i--) { if (full[r + i]) last = i; if (last - i <= FAR) side[r + i] = Math.min(side[r + i], last - i) } }
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
      let g = 1e6; const a = Math.max(0, j - FAR), b = Math.min(ny - 1, j + FAR); for (let k = a; k <= b; k++) { const s = side[k * nx + i]; if (s < 1e6) { const d = (s * s + (k - j) ** 2) * CELL * CELL; if (d < g) g = d } }
      out[j * nx + i] = Math.sqrt(Math.min(g, 0.49 ** 2 + 1e-4)) * (g >= 0.25 - 1e-12 ? 9 : 1)
    }
    return out
  }

  open(x, y, shape, margin) {
    const i = Math.trunc((x - this.x0) / CELL), j = Math.trunc((y - this.y0) / CELL); if (!(i >= 0 && i < this.nx && j >= 0 && j < this.ny)) return false
    const [back, front, side] = this.shapes[shape], g = this.gap[j * this.nx + i]
    if (g > Math.hypot(Math.max(-back, front) + margin, side + margin) + 1.5 * CELL) return true
    return g < Math.min(-back, front, side) + margin - 1.5 * CELL ? false : null
  }

  fits(x, y, th, shape = 'driving', margin = 0.03) {
    const key = shape + margin; let d = this.dots[key]
    if (!d) {
      const [back, front, side] = this.shapes[shape], line = (a, b, n) => Array.from({ length: n }, (_, i) => a + (b - a) * i / (n - 1))
      const u = line(back - margin, front + margin, Math.trunc((front - back + 2 * margin) / CELL * 1.3) + 2), v = line(-side - margin, side + margin, Math.trunc((2 * side + 2 * margin) / CELL * 1.3) + 2)
      const e = v.flatMap((q, j) => u.map((p, i) => [p, q, Math.min(i, j, u.length - 1 - i, v.length - 1 - j)])).sort((a, b) => a[2] - b[2]); d = this.dots[key] = Float64Array.from(e.flatMap((q) => [q[0], q[1]]))          // the rim first: it hits first
    }
    const c = Math.cos(th), s = Math.sin(th)
    for (let k = 0; k < d.length; k += 2) { const i = Math.floor((x + d[k] * c - d[k + 1] * s - this.x0) / CELL), j = Math.floor((y + d[k] * s + d[k + 1] * c - this.y0) / CELL); if (i < 0 || j < 0 || i >= this.nx || j >= this.ny || this.full[j * this.nx + i]) return false }
    return true
  }

  /** Way points [x, y, heading] or null: it drives along eight directions and turns on the spot. */
  route(start, goal, shape, margin) {
    const turn = 2 * Math.PI / TURNS, dirs = Array.from({ length: TURNS }, (_, k) => [Math.round(Math.cos(k * turn)), Math.round(Math.sin(k * turn))])
    const g = [even((start[0] - goal[0]) / STEP), even((start[1] - goal[1]) / STEP)], first = [...g, mod(even(start[2] / turn), TURNS)], end = mod(even(goal[2] / turn), TURNS)
    const at = (n) => [goal[0] + n[0] * STEP, goal[1] + n[1] * STEP], id = (n) => ((n[0] + 2048) * 4096 + n[1] + 2048) * TURNS + n[2], ok = new Map(), mid = new Map()
    const free = (n) => { const k = id(n); let v = ok.get(k); if (v === undefined) { v = this.open(...at(n), shape, margin) ?? this.fits(...at(n), n[2] * turn, shape, margin); ok.set(k, v) } return v }
    const swing = (n, s) => { const a = s > 0 ? n[2] : mod(n[2] - 1, TURNS), k = id([n[0], n[1], a]); let v = mid.get(k); if (v === undefined) { v = this.open(...at(n), shape, margin); if (v === null) { v = true; for (let i = 0; i < 7 && v; i++) v = this.fits(...at(n), (a + i / 6) * turn, shape, margin) } mid.set(k, v) } return v }
    const rest = (n) => STEP * Math.hypot(n[0], n[1]) + 0.3 * Math.min(mod(n[2] - end, TURNS), mod(end - n[2], TURNS)), last = id([0, 0, end])
    const cost = new Map([[id(first), 0]]), back = new Map([[id(first), null]]), done = new Set(), heap = [[rest(first), first]]
    const push = (e) => { let i = heap.push(e) - 1; while (i) { const p = (i - 1) >> 1; if (heap[p][0] <= e[0]) break; heap[i] = heap[p]; i = p } heap[i] = e }
    const pop = () => { const top = heap[0], e = heap.pop(), n = heap.length; if (n) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= n) break; if (c + 1 < n && heap[c + 1][0] < heap[c][0]) c++; if (heap[c][0] >= e[0]) break; heap[i] = heap[c]; i = c } heap[i] = e } return top }
    let hit = null
    while (heap.length) {
      const [, n] = pop(), k = id(n); if (done.has(k)) continue; done.add(k); if (k === last) { hit = n; break }
      const [dx, dy] = dirs[n[2]], len = STEP * Math.hypot(dx, dy), near = [[[n[0] + dx, n[1] + dy, n[2]], len], [[n[0] - dx, n[1] - dy, n[2]], len * 1.3]]
      for (const s of [1, -1]) if (swing(n, s)) near.push([[n[0], n[1], mod(n[2] + s, TURNS)], 0.3])
      for (const [q, c] of near) { const v = cost.get(k) + c, i = id(q); if (v < (cost.get(i) ?? 1e9) && free(q)) { cost.set(i, v); back.set(i, n); push([v + rest(q), q]) } }
    }
    if (!hit) return null
    const path = []; for (let n = hit; n; n = back.get(id(n))) path.unshift([...at(n), n[2] * turn]); path.cost = cost.get(last); return path
  }
}

// ---- the arm --------------------------------------------------------------------------------------------------------
const GAP = 0.025, DEEP = 0.024, CARRY = 0.215, SLOPES = [75, 65, 55, 45].map((a) => a * Math.PI / 180)
function reaches(A, x, z, down) {
  const [l1, a0] = [Math.hypot(...A.upper), Math.atan2(A.upper[1], A.upper[0])], [l2, b0] = [Math.hypot(...A.lower), Math.atan2(A.lower[1], A.lower[0])], reach = A.hand + A.finger, spare = 0.02
  const u = x - A.shoulder[0] - reach * Math.cos(-down), v = z - A.shoulder[1] - reach * Math.sin(-down); if (u + A.shoulder[0] < A.keep_out[0] && v + A.shoulder[1] < A.keep_out[1]) return false
  const c = (u * u + v * v - l1 * l1 - l2 * l2) / (2 * l1 * l2); if (!(c > -1 && c < 1)) return false
  const bend = Math.acos(c), b = Math.atan2(v, u) - Math.atan2(l1 * Math.sin(bend), l2 + l1 * Math.cos(bend)), lift = b + bend - a0, elbow = lift + b0 - b, wrist = lift - elbow + down
  return [['pan', 0], ['lift', lift], ['elbow', elbow], ['wrist', wrist], ['roll', 0]].every(([k, t]) => { const [lo, hi] = A.limits[k]; if (!(t >= lo && t <= hi) && k !== 'pan' && k !== 'roll') t = mod(t + Math.PI, 2 * Math.PI) - Math.PI; return t >= lo + spare && t <= hi - spare })
}
/** How many metres of reach are left over when one slope of the hand has to serve both heights; below 0 it cannot be done. */
export function reach(A, raise, table, worktop, inside = 0.13, mug = { height: 0.09, radius: 0.0405 }) {
  const height = (foot) => foot + mug.height - DEEP - FOOT[2] - raise, near = FRONT + GAP + inside - FOOT[0], nearI = FRONT + GAP + mug.radius + 0.02 - FOOT[0]
  const span = (foot, lift, out, down) => {
    let a = null, b; const far = (DEEP + 0.015) / Math.sin(down), z = height(foot)
    for (let k = 14; k < 90; k++) { const x = k * 0.005, spots = [[x, z], [x, height(foot + lift)]]; if (out) for (const up of [-0.01, 0, 0.02]) spots.push([x, z + up], [x - far * Math.cos(down), z + up + far * Math.sin(down)]); if (spots.every(([u, w]) => reaches(A, u, w, down))) { a ??= x; b = x } }
    return a === null ? null : [a, b]
  }
  let best = -1
  for (const down of SLOPES) { const a = span(table, 0.06, true, down), b = span(worktop, 0.012, true, down), c = span(worktop, 0.025, false, down); if (!a || !b || !c) continue; best = Math.max(best, Math.min(a[1] - Math.max(near, a[0]), b[1] - Math.max(nearI, b[0]), Math.min(CARRY, c[1]) - c[0])); if (best > 0.03) break }
  return best
}

/** Everything the planner reports. `place` and `boxes` are what goes into the two files. */
export function check({ place, boxes, raise }, robot) {
  const w = new Ways(boxes, robot, raise), T = place.table, I = place.island, up = Math.PI / 2, out = { legs: [], poses: [] }
  const leg = (a, b, shape) => { for (const margin of MARGINS) { const way = w.route(a, b, shape, margin); if (way) return { way: way.map((p) => p.slice(0, 3)), margin } } return { way: null, margin: 0 } }
  const pose = (name, p, shape, margin) => out.poses.push({ name, p, shape, ok: w.fits(...p, shape, margin) })
  pose('start', place.start, 'driving', 0.02)
  for (const d of [-0.12, 0, 0.12]) pose('table', [T.edge_x - FRONT - GAP, T.y + d - FOOT[1] - ASIDE, 0], 'working', 0)          // the mug stands up to 12 cm to either side
  pose('island', [I.x + FOOT[1], I.edge_y - FRONT - GAP, up], 'working', 0)
  out.legs = [leg(place.start, [T.edge_x - 0.62, T.y - FOOT[1], 0], 'driving'), leg([T.edge_x - 0.55, T.y - FOOT[1], 0], [I.x + FOOT[1], I.edge_y - 0.62, up], 'carrying')]
  const spare = (r) => Math.min(...[0.095, 0.13, 0.18].map((k) => reach(robot.arm, r, T.height, I.height, k)))
  out.spare = spare(raise); const good = []; for (let r = 0; r <= 0.301; r += 0.01) if (spare(r) >= 0.02) good.push(Math.round(r * 100) / 100)
  out.raise = good.length ? [good[0], good.at(-1)] : null; return out
}

if (typeof WorkerGlobalScope !== 'undefined' && self instanceof WorkerGlobalScope) {
  const robot = fetch(new URL('../robots/xlerobot.json', import.meta.url)).then((r) => r.json())
  self.onmessage = async ({ data }) => { try { self.postMessage({ n: data.n, ...check(data, await robot) }) } catch (e) { self.postMessage({ n: data.n, error: String(e) }) } }
}
