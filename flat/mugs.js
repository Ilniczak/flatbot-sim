// Mugs and other things for the robot's eyes to learn from. Everything here stands on z = 0 with z up, in metres.
import * as THREE from 'three'

const srgb = (c) => new THREE.Color().setRGB(...c, THREE.SRGBColorSpace), css = (c) => `rgb(${c.map((v) => Math.round(v * 255)).join()})`
const dice = (seed) => () => { seed = (seed + 0x6d2b79f5) | 0; let t = Math.imul(seed ^ (seed >>> 15), 1 | seed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296 }
const upright = (g) => g.rotateX(Math.PI / 2), lathe = (p, n = 48) => upright(new THREE.LatheGeometry(p.map((q) => new THREE.Vector2(...q)), n))
function painted(w, h, draw) { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; return t }

/** What is painted on the outside: none, dots, flowers, stripes, bands or a picture. */
function pattern(kind, seed, ground, ink) {
  const r = dice(seed)
  return painted(512, 192, (x, w, h) => {
    x.fillStyle = css(ground); x.fillRect(0, 0, w, h); x.fillStyle = x.strokeStyle = css(ink)
    const disc = (a, b, s) => { x.beginPath(); x.arc(a, b, s, 0, 7); x.fill() }
    if (kind === 'dots' || kind === 'flowers') { const s = 10 + r() * 30, k = 0.2 + r() * 0.22; for (let j = 0, b = 0; b < h + s; b += s * 0.87, j++) for (let a = (j % 2) * s / 2; a < w; a += s) { if (kind === 'dots') disc(a, b, s * k); else for (let i = 0; i < 6; i++) disc(a + Math.cos(i * 1.047) * s * 0.3, b + Math.sin(i * 1.047) * s * 0.3, s * 0.13) } }
    if (kind === 'stripes') { const s = 8 + r() * 40; for (let a = 0; a < w; a += s) x.fillRect(a, 0, s * (0.2 + 0.4 * r()), h) }
    if (kind === 'bands') for (let i = 0; i < 1 + r() * 4; i++) x.fillRect(0, r() * h, w, 4 + r() * 40)
    if (kind === 'picture') for (let i = 0; i < 4; i++) { const a = r() * w, b = h * (0.3 + 0.4 * r()); for (let j = 0; j < 9; j++) { x.fillStyle = css([r(), r(), r()]); r() < 0.5 ? disc(a + r() * 60, b + r() * 50 - 25, 4 + r() * 18) : x.fillRect(a + r() * 60, b + r() * 60 - 30, 6 + r() * 50, 3 + r() * 14) } }
  })
}

/** m: height, radius (of the rim), base (radius of the body as a share of the rim's), flare (1 a cone, 6 only the lip turns out), round (of the foot), reach, thick, top, low (handle), color, inner, grip, ink, kind, seed, rough. */
export function mug(m) {
  const H = m.height, R = m.radius, W = 0.004, g = new THREE.Group(), at = (t) => (m.base + (1 - m.base) * t ** m.flare) * R * (t < 0.25 ? 1 - m.round * (1 - t / 0.25) ** 2 : 1), n = 24, out = [], ins = []
  for (let i = 0; i <= n; i++) out.push([at(i / n), H * i / n])
  for (let i = 0; i <= n; i++) ins.push([Math.max(0, at(1 - i / n) - W), Math.max(0.005, H * (1 - i / n))]); ins.push([0, 0.005])
  const mat = (o) => new THREE.MeshStandardMaterial({ roughness: m.rough, side: THREE.DoubleSide, ...o }), add = (geo, o) => { const a = new THREE.Mesh(geo, mat(o)); a.castShadow = a.receiveShadow = true; g.add(a) }
  add(lathe(out), m.kind === 'none' ? { color: srgb(m.color) } : { map: pattern(m.kind, m.seed, m.color, m.ink) }); add(lathe(ins), { color: srgb(m.inner) })
  add(new THREE.TorusGeometry(R - W / 2, W / 2, 8, 48).translate(0, 0, H), { color: srgb(m.inner) })
  const a = at(m.top) - W / 2, b = at(m.low) - W / 2, x = R + m.reach - m.thick, z = (t) => H * t, v = (p, q) => new THREE.Vector3(p, 0, q), mid = (m.top + m.low) / 2
  add(new THREE.TubeGeometry(new THREE.CatmullRomCurve3([v(a, z(m.top)), v(a + (x - a) * 0.6, z(m.top + 0.02)), v(x, z(mid + (m.top - mid) * 0.45)), v(x, z(mid - (mid - m.low) * 0.35)), v(b + (x - b) * 0.55, z(m.low + 0.02)), v(b, z(m.low))]), 32, m.thick, 8).scale(1, m.wide, 1), { color: srgb(m.grip) })
  return g
}

const glass = { transparent: true, opacity: 0.35, roughness: 0.08 }
const KINDS = {
  glass: () => [[lathe([[0, 0.004], [0.03, 0.004], [0.034, 0.11], [0.031, 0.11], [0.028, 0.01], [0, 0.01]]), glass]],
  tankard: () => [[lathe([[0, 0.004], [0.036, 0.004], [0.038, 0.11], [0.034, 0.11], [0.032, 0.012], [0, 0.012]]), glass], [new THREE.TorusGeometry(0.028, 0.005, 8, 24).rotateX(Math.PI / 2).translate(0.045, 0, 0.055), glass]],
  bottle: () => [[lathe([[0, 0], [0.036, 0], [0.04, 0.02], [0.04, 0.17], [0.03, 0.22], [0.013, 0.26], [0.013, 0.29], [0, 0.29]]), { ...glass, opacity: 0.55 }], [lathe([[0.041, 0.05], [0.041, 0.13]]), { color: 0xeeeedd }]],
  can: () => [[lathe([[0, 0], [0.033, 0], [0.033, 0.115], [0, 0.115]]), { roughness: 0.3 }]],
  roll: () => [[new THREE.CylinderGeometry(0.05, 0.05, 0.23, 32, 1, true).translate(0, 0, 0.05), { color: 0xf2f0ea }], [new THREE.CylinderGeometry(0.02, 0.02, 0.231, 24).translate(0, 0, 0.05), { color: 0x5a4632 }]],
  jar: () => [[new THREE.BoxGeometry(0.08, 0.08, 0.15).translate(0, 0, 0.075), glass], [lathe([[0, 0.15], [0.036, 0.15], [0.036, 0.18], [0, 0.18]]), { roughness: 0.5 }]],
  plate: () => [[lathe([[0, 0.003], [0.07, 0.003], [0.105, 0.018], [0.103, 0.02], [0.07, 0.006], [0, 0.006]]), {}]],
  bowl: () => [[lathe([[0, 0.003], [0.035, 0.003], [0.075, 0.06], [0.072, 0.06], [0.033, 0.008], [0, 0.008]]), {}]],
  box: () => [[new THREE.BoxGeometry(0.12, 0.07, 0.05).translate(0, 0, 0.025), {}]], book: () => [[new THREE.BoxGeometry(0.21, 0.15, 0.02).translate(0, 0, 0.01), {}]], ball: () => [[new THREE.SphereGeometry(0.036, 24, 16).translate(0, 0, 0.036), {}]]
}
export function thing(kind, color) { const g = new THREE.Group(); for (const [geo, o] of KINDS[kind]()) { const a = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: srgb(color), roughness: 0.4, side: THREE.DoubleSide, ...o })); a.castShadow = !o.transparent; g.add(a) } return g }

/** Another surface laid over the table: c: x, y, z, turn, width, depth, color, ink, kind (plain, wood, check, speck), stains, seed. */
export function cloth(c) {
  const r = dice(c.seed), map = painted(512, 512, (x, w, h) => {
    x.fillStyle = css(c.color); x.fillRect(0, 0, w, h); x.fillStyle = x.strokeStyle = css(c.ink); x.globalAlpha = 0.5
    if (c.kind === 'wood') for (let i = 0; i < 90; i++) { x.lineWidth = 0.5 + r() * 3; x.globalAlpha = 0.1 + r() * 0.4; const y = r() * h, k = r() * 16 - 8; x.beginPath(); x.moveTo(0, y); x.bezierCurveTo(w / 3, y + k, w * 0.66, y - k, w, y + k); x.stroke() }
    if (c.kind === 'check') { const s = 16 + r() * 50; for (let i = 0; i < w; i += s) { x.fillRect(i, 0, s / 2, h); x.fillRect(0, i, w, s / 2) } }
    if (c.kind === 'speck') for (let i = 0; i < 1500; i++) x.fillRect(r() * w, r() * h, 1 + r() * 3, 1 + r() * 3)
    for (let i = 0; i < c.stains; i++) { x.globalAlpha = 0.15 + r() * 0.35; x.strokeStyle = '#a07040'; x.lineWidth = 1 + r() * 4; x.beginPath(); x.arc(r() * w, r() * h, 22, r() * 6, 6 + r() * 5); x.stroke() }
  })
  const m = new THREE.Mesh(new THREE.PlaneGeometry(c.width, c.depth), new THREE.MeshStandardMaterial({ map, roughness: 0.6 })); m.receiveShadow = true; m.position.set(c.x, c.y, c.z); m.rotation.z = c.turn; return m
}
/** Another table or worktop in front of the real one: s: x, y (its middle), z (top), turn, width, depth, corner (radius), thick, back (how far its body stands back), body and side (colours), drawers, grip and split (its front), floor (colour or none), and top (as for cloth). */
export function slab(s) {
  const g = new THREE.Group(), w = s.width / 2, d = s.depth / 2, r = Math.min(s.corner, w, d), k = 24, line = []
  for (const [x, y, a] of [[w - r, d - r, 0], [r - w, d - r, 1], [r - w, r - d, 2], [w - r, r - d, 3]]) for (let i = 0; i <= k; i++) { const t = (a + i / k) * Math.PI / 2; line.push(new THREE.Vector2(x + r * Math.cos(t), y + r * Math.sin(t))) }
  const plain = (c) => new THREE.MeshStandardMaterial({ color: srgb(c), roughness: s.rough }), over = cloth({ ...s.top, x: 0, y: 0, z: 0, turn: 0, width: 1, depth: 1 }), top = over.material; top.roughness = s.rough; over.geometry.dispose()
  const geo = new THREE.ExtrudeGeometry(new THREE.Shape(line), { depth: s.thick, bevelEnabled: false }), uv = geo.attributes.uv; for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * 0.8 + 0.5, uv.getY(i) * 0.8 + 0.5); top.map.wrapS = top.map.wrapT = THREE.RepeatWrapping
  const slab = new THREE.Mesh(geo, [top, s.same ? top : plain(s.side)]); slab.position.z = -s.thick; const c = Math.max(0.1, 1 - s.back / Math.min(w, d)), body = new THREE.Mesh(new THREE.ExtrudeGeometry(new THREE.Shape(line.map((v) => v.clone().multiplyScalar(c))), { depth: s.z - s.thick - 0.004, bevelEnabled: false }), s.same ? top : plain(s.body)); body.position.z = 0.002 - s.z
  if (s.drawers) { const front = -d * c - 0.001, tall = (s.z - s.thick) / s.drawers, wide = 2 * w * c - 2 * r          // grooves and handles on the near side
    const bar = (x, z, a, b, deep, look) => { const m = new THREE.Mesh(new THREE.BoxGeometry(a, deep, b), look); m.position.set(x, front - deep / 2 + 0.001, z); g.add(m) }, dark = new THREE.MeshStandardMaterial({ color: 0x140f0c }), metal = new THREE.MeshStandardMaterial({ color: srgb(s.grip), roughness: 0.25, metalness: 0.6 })
    for (let i = 0; i < s.drawers; i++) { const z = -s.thick - i * tall; bar(0, z - tall, wide, 0.004, 0.002, dark.clone()); for (const x of [-0.5, 0, 0.5].map((v) => (v + s.split - 0.5) * wide * 0.7)) if (Math.abs(x) < wide / 2 - 0.1) bar(x, z - 0.06, 0.14, 0.012, 0.025, metal.clone()) }
    for (const x of [-0.5, 0, 0.5].map((v) => (v + s.split - 0.25) * wide * 0.7)) if (Math.abs(x) < wide / 2) bar(x, (-s.z - s.thick) / 2, 0.005, s.z - s.thick - 0.01, 0.002, dark.clone()) }
  g.add(slab, body); if (s.floor) { const f = new THREE.Mesh(new THREE.PlaneGeometry(5, 5), plain(s.floor)); f.position.z = 0.004 - s.z; g.add(f) }
  g.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true }); g.position.set(s.x, s.y, s.z); g.rotation.z = s.turn; return g
}
export function drop(o) { o.removeFromParent(); o.traverse((k) => { if (k.isMesh) { k.geometry.dispose(); for (const m of [k.material].flat()) { m.map?.dispose(); m.dispose() } } }) }
