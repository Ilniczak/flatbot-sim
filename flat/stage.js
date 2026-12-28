// The invented flat from home.py with the recorded robot in it, for the page, the film and the robot's own camera.
import * as THREE from 'three'

const here = (f) => new URL(f, import.meta.url).href
const quat = ([w, x, y, z]) => new THREE.Quaternion(x, y, z, w), rand = (s) => () => (s = (s * 16807) % 2147483647) / 2147483647
const linear = (c) => new THREE.Color(c)

export function canvas(w, h, draw) { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h); const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t }
const grain = (x, w, h, r, n, dark, X = 0, Y = 0) => { for (let i = 0; i < n; i++) { const y = Y + r() * h; x.strokeStyle = `rgba(${r() < 0.5 ? '70,40,15' : '255,235,205'},${dark * r()})`; x.lineWidth = 0.5 + r() * 2; x.beginPath(); x.moveTo(X, y); x.bezierCurveTo(X + w * 0.3, y + (r() - 0.5) * 8, X + w * 0.6, y + (r() - 0.5) * 8, X + w, y); x.stroke() } }

// Each texture covers so many metres, and is multiplied with the part's own colour.
export const LOOKS = {
  wood: { size: [1.2, 0.6], rough: 0.55, draw: (x, w, h) => { x.fillStyle = '#fff'; x.fillRect(0, 0, w, h); grain(x, w, h, rand(5), 130, 0.16) } },
  floor: { size: [2.4, 1.28], rough: 0.5, draw: (x, w, h) => { const r = rand(9), n = 8, b = h / n; for (let j = 0; j < n; j++) { const o = (j * 0.37 % 1) * w; for (const X of [o - w, o]) { const s = 190 + rand(j + 3)() * 60 + (j * 53 % 40); x.save(); x.beginPath(); x.rect(X, j * b, w, b); x.clip(); x.fillStyle = `rgb(${Math.min(255, s + 8)},${Math.min(255, s)},${Math.min(255, s - 6)})`; x.fillRect(X, j * b, w, b); grain(x, w, b, rand(j + 21), 34, 0.17, X, j * b); x.strokeStyle = 'rgba(60,35,15,.55)'; x.lineWidth = 2; x.strokeRect(X, j * b, w, b); x.restore() } } r() } },
  tiles: { size: [0.6, 0.3], rough: 0.25, draw: (x, w, h) => { x.fillStyle = '#b9b4a8'; x.fillRect(0, 0, w, h); const r = rand(3); for (let j = 0; j < 4; j++) for (let i = -1; i < 4; i++) { const s = 238 + r() * 17; x.fillStyle = `rgb(${s},${s},${s - 3})`; x.fillRect((i + (j % 2) / 2) * w / 4 + 2, j * h / 4 + 2, w / 4 - 4, h / 4 - 4) } } },
  stone: { size: [1, 1], rough: 0.3, draw: (x, w, h) => { x.fillStyle = '#fff'; x.fillRect(0, 0, w, h); const r = rand(8); for (let i = 0; i < 900; i++) { x.fillStyle = `rgba(90,85,80,${r() * 0.16})`; x.fillRect(r() * w, r() * h, 1 + r() * 3, 1 + r() * 3) } } },
  cloth: { size: [0.25, 0.25], rough: 0.95, draw: (x, w, h) => { x.fillStyle = '#fff'; x.fillRect(0, 0, w, h); const r = rand(12); for (let i = 0; i < 6000; i++) { x.fillStyle = `rgba(0,0,0,${r() * 0.1})`; x.fillRect(r() * w, r() * h, 3, 1) } } },
  paint: { rough: 0.75 }, metal: { rough: 0.35, metal: 0.35 }, leaf: { rough: 0.8 }, lamp: { rough: 0.9, glow: 0.7 },
}
LOOKS.rug = { ...LOOKS.cloth, size: [0.5, 0.5] }

export class Home {
  constructor(canvasEl, w, h) {
    this.gl = new THREE.WebGLRenderer({ canvas: canvasEl, antialias: true, preserveDrawingBuffer: true }); this.gl.setPixelRatio(1); this.gl.setSize(w, h, false); this.gl.toneMapping = THREE.NeutralToneMapping; this.gl.toneMappingExposure = 1
    this.gl.shadowMap.enabled = true; this.gl.shadowMap.type = THREE.PCFSoftShadowMap; this.gl.setClearColor(0xdfe5e4)
    this.scene = new THREE.Scene(); this.camera = new THREE.PerspectiveCamera(30, w / h, 0.05, 100); this.eye = new THREE.PerspectiveCamera(43.3, 16 / 9, 0.02, 40)
    const s = this.sun = new THREE.DirectionalLight(0xfff0dc, 1.9), c = s.shadow.camera; s.position.set(0.6, 9, 4.6); s.target.position.set(4.4, 0, -3.3); s.castShadow = true; s.shadow.mapSize.set(4096, 4096); Object.assign(c, { left: -6.5, right: 6.5, top: 6.5, bottom: -6.5, near: 1, far: 22 }); s.shadow.bias = -0.0004; s.shadow.normalBias = 0.012; s.shadow.radius = 5; this.scene.add(s, s.target)
    const env = new THREE.Scene(); env.background = new THREE.Color(0.85, 0.87, 0.9); const top = new THREE.Mesh(new THREE.PlaneGeometry(30, 30).rotateX(Math.PI / 2), new THREE.MeshBasicMaterial({ color: new THREE.Color(1.7, 1.7, 1.7) })), low = new THREE.Mesh(new THREE.PlaneGeometry(30, 30).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ color: new THREE.Color(0.42, 0.34, 0.26) })); top.position.y = 6; low.position.y = -4; env.add(top, low)
    this.env = new THREE.PMREMGenerator(this.gl).fromScene(env, 0.03).texture
  }

  async load(tape) {
    const home = await (await fetch(here('home.json'))).json(), light = await new THREE.TextureLoader().loadAsync(here('light.png'))
    light.flipY = false; light.colorSpace = THREE.SRGBColorSpace; light.channel = 1; light.generateMipmaps = false; light.minFilter = THREE.LinearFilter
    this.fixed = new THREE.Group(); this.scene.add(this.fixed); this.mats = []
    for (const look of new Set(home.parts.map((p) => p.look))) {
      const L = LOOKS[look], list = home.parts.filter((p) => p.look === look), pos = [], nor = [], col = [], uv = [], uv1 = []
      for (const p of list) this._part(p, L, home.size, pos, nor, col, uv, uv1)
      const g = new THREE.BufferGeometry(); for (const [k, a, n] of [['position', pos, 3], ['normal', nor, 3], ['color', col, 3], ['uv', uv, 2], ['uv1', uv1, 2]]) g.setAttribute(k, new THREE.Float32BufferAttribute(a, n))
      const m = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: L.rough, metalness: L.metal ?? 0, lightMap: light, lightMapIntensity: 1.25 * Math.PI * 0.86, map: L.draw ? canvas(1024, Math.round(1024 * L.size[1] / L.size[0]), L.draw) : null })
      if (L.metal) { m.envMap = this.env; m.envMapIntensity = 0.4 } if (L.glow) { m.emissive.set(0xffe2b0); m.emissiveIntensity = L.glow }
      const o = new THREE.Mesh(g, m); o.castShadow = look !== 'floor'; o.receiveShadow = true; this.fixed.add(o); this.mats.push(m)
    }
    this._robot(tape); this._under()
  }

  // One part of the home as triangles, in the picture's axes (y up).
  _part(p, L, S, pos, nor, col, uv, uv1) {
    const c = linear(p.color), size = L.size ?? [1, 1], long = p.half[0] >= p.half[1] ? 0 : 1, off = L === LOOKS.wood ? (p.at[0] * 7.3 + p.at[1] * 3.1) % 1 : 0
    const add = (P, N, l) => { pos.push(P[0], P[2], -P[1]); nor.push(N[0], N[2], -N[1]); col.push(c.r, c.g, c.b); uv1.push(l[0] / S, l[1] / S)
      const n = N.map(Math.abs); let a, b; if (n[2] >= n[0] && n[2] >= n[1]) { a = P[long]; b = P[1 - long] } else { const w = n[0] > n[1] ? 1 : 0; a = P[w]; b = P[2]; if (L === LOOKS.wood && p.half[2] > p.half[w]) [a, b] = [b, a] } if (L === LOOKS.floor) { a = P[0]; b = P[1] } uv.push(a / size[0] + off, b / size[1] + off * 1.7) }
    if (p.shape === 'box') {
      for (const [ax, sg, X, Y, n0, n1] of p.light) {
        const [a, b] = [0, 1, 2].filter((k) => k !== ax), N = [0, 0, 0]; N[ax] = sg
        const at = (u, v) => { const P = [...p.at]; P[ax] += sg * p.half[ax]; P[a] += u * p.half[a]; P[b] += v * p.half[b]; return [P, N, [X + (u + 1) / 2 * n0, Y + (v + 1) / 2 * n1]] }
        const q = [at(-1, -1), at(1, -1), at(1, 1), at(-1, 1)], turn = (sg > 0) === (ax !== 1); for (const k of turn ? [0, 1, 2, 0, 2, 3] : [0, 2, 1, 0, 3, 2]) add(...q[k])
      }
      return
    }
    const g = (p.shape === 'rod' ? new THREE.CylinderGeometry(1, 1, 2, p.half[0] > 0.08 ? 48 : 20) : new THREE.SphereGeometry(1, 20, 14)).toNonIndexed(), P = g.attributes.position, N = g.attributes.normal, [, , X, Y, n0, n1] = p.light[0]
    for (let i = 0; i < P.count; i++) {
      const v = [P.getX(i), -P.getZ(i), P.getY(i)], n = [N.getX(i) / p.half[0], -N.getZ(i) / p.half[1], N.getY(i) / p.half[2]], l = Math.hypot(...n)
      add(v.map((a, k) => p.at[k] + a * p.half[k]), n.map((a) => a / l), [X + n0 / 2, Y + 0.5 + (v[2] + 1) / 2 * (n1 - 1)])
    }
  }

  use(tape) { this.tape = tape; const n = tape.joints.length; this.col = { joint: Object.fromEntries(tape.joints.map((k, i) => [k, 4 + i])), mug: 4 + n, grip: 11 + n } }

  _robot(tape) {
    this.use(tape); const { bodies, meshes } = tape, geo = Object.fromEntries(Object.entries(meshes).map(([k, { v, f }]) => { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(v, (a) => a / 1e4), 3)); g.setIndex(f); const flat = g.toNonIndexed(); flat.computeVertexNormals(); return [k, flat] }))
    const world = this.robot = new THREE.Group(); world.rotation.x = -Math.PI / 2; this.scene.add(world)
    this.nodes = bodies.map((b) => {
      const o = new THREE.Group(); o.position.fromArray(b.pos); o.quaternion.copy(quat(b.quat))
      for (const p of b.look) {
        const g = p.mesh ? geo[p.mesh] : p.box ? new THREE.BoxGeometry(...p.box.map((s) => 2 * s)) : new THREE.CylinderGeometry(p.cylinder[0], p.cylinder[0], 2 * p.cylinder[1], 32).rotateX(Math.PI / 2)
        const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: new THREE.Color().setRGB(...p.color, THREE.SRGBColorSpace), roughness: b.name === 'mug' ? 0.3 : 0.55, envMap: this.env, envMapIntensity: 0.75 })); m.position.fromArray(p.pos); m.quaternion.copy(quat(p.quat)); m.castShadow = m.receiveShadow = true; o.add(m)
      }
      return o
    })
    this._cart(this.nodes[bodies.findIndex((b) => b.name === 'chassis')], tape.raise)
    bodies.forEach((b, i) => (b.parent < 0 ? world : this.nodes[b.parent]).add(this.nodes[i]))
    this.hinges = bodies.flatMap((b, i) => b.joint && this.col.joint[b.joint.name] !== undefined ? [{ node: this.nodes[i], name: b.joint.name, axis: new THREE.Vector3(...b.joint.axis), at: new THREE.Vector3(...b.joint.at), pos: new THREE.Vector3(...b.pos), quat: quat(b.quat) }] : [])
    this.cart = this.nodes[bodies.findIndex((b) => b.name === 'chassis')]; this.mug = this.nodes[bodies.findIndex((b) => b.name === 'mug')]
  }

  // The physics knows the cart as plain blocks. Here the same outline gets open shelves, wheels and the neck; `raise` is how much the arms were lifted.
  _cart(cart, raise) {
    const old = [...cart.children], steel = new THREE.Color(0x2f8f78), dark = new THREE.Color(0x26292a), add = (g, color, x, y, z, o = {}) => { const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color, roughness: 0.5, envMap: this.env, envMapIntensity: 0.75, ...o })); m.position.set(x, y, z); m.castShadow = m.receiveShadow = true; cart.add(m); return m }, box = (x, y, z) => new THREE.BoxGeometry(x, y, z)
    this.lift = new THREE.Group(); this.riser = new THREE.Group(); this.ballast = new THREE.Group(); cart.add(this.lift, this.riser, this.ballast)
    for (const m of old) { const p = m.geometry.parameters, z = m.position.z, h = p.depth ?? 0; if (!(z > 0.8 && !(p.width > 0.119 && p.height > 0.38))) { cart.remove(m); continue } this.lift.add(m) }          // the riser is drawn anew; everything above it moves with it
    const D = 0.35, W = 0.45, t = 0.006, trays = [[0.135, 0.225], [0.405, 0.495], [0.685, 0.773]]
    for (const [a, b] of trays) { add(box(D, W, t), steel, 0, 0, a); for (const s of [-1, 1]) { add(box(D, t, b - a), steel, 0, s * (W / 2 - t / 2), (a + b) / 2); add(box(t, W, b - a), steel, s * (D / 2 - t / 2), 0, (a + b) / 2); add(box(D + 0.008, 0.01, 0.008), steel, 0, s * W / 2, b); add(box(0.01, W + 0.008, 0.008), steel, s * D / 2, 0, b) } }
    for (const x of [-1, 1]) for (const y of [-1, 1]) { add(box(0.014, 0.014, 0.71), steel, x * (D / 2 - 0.01), y * (W / 2 - 0.004), 0.42); add(new THREE.CylinderGeometry(0.03, 0.03, 0.02, 24), dark, x * 0.1075, y * (W / 2 - 0.045), 0.03); add(box(0.02, 0.03, 0.05), dark, x * 0.1075, y * (W / 2 - 0.045), 0.075) }
    for (const y of [-1, 1]) { add(new THREE.CylinderGeometry(0.0635, 0.0635, 0.03, 36), dark, 0, y * W / 2, 0.066); add(new THREE.CylinderGeometry(0.03, 0.03, 0.034, 24), new THREE.Color(0xc9ccca), 0, y * W / 2, 0.066) }
    add(box(0.12, 0.2, 0.124), new THREE.Color(0x3a3f42), 0.06, 0, 0.2)                                   // battery
    const top = 0.685 + raise, front = D / 2 - 0.0125, white = new THREE.Color(0xf1efe9), into = (g, m) => { cart.remove(m); g.add(m); return m }
    into(this.lift, add(box(0.1216, 0.386, 0.0826), new THREE.Color(0x3d4245), front - 0.0608, 0, top + 0.0413))
    into(this.lift, add(new THREE.CylinderGeometry(0.014, 0.014, 0.13, 20).rotateX(Math.PI / 2), dark, 0.055, 0, 1.18 + raise - 0.06)); into(this.lift, add(new THREE.CylinderGeometry(0.012, 0.012, 0.012, 24).rotateZ(Math.PI / 2), dark, 0.123, 0, 1.18 + raise, { roughness: 0.15 }))
    if (raise > 0) for (const s of [-1, 1]) { into(this.riser, add(box(0.1216, 0.189, raise), white, front - 0.0608, s * 0.0965, 0.685 + raise / 2)); into(this.riser, add(box(0.21, 0.016, 0.04), white, front - 0.226, s * 0.098, 0.79)) }
    const sand = new THREE.Color(0xe0a63c); for (const [l, h, z] of [[0.24, 0.087, 0.138], [0.3, 0.093, 0.408]]) { const m = into(this.ballast, add(box(0.09, l, h), sand, -D / 2 + 0.055, 0, z + h / 2, { roughness: 0.85 })); m.name = 'ballast' }
  }

  // A soft dark patch below the cart and below a standing mug, where the baked light knows nothing of them.
  _under() {
    const t = canvas(128, 128, (x) => { const g = x.createRadialGradient(64, 64, 8, 64, 64, 64); g.addColorStop(0, 'rgba(0,0,0,.75)'); g.addColorStop(0.55, 'rgba(0,0,0,.45)'); g.addColorStop(1, 'rgba(0,0,0,0)'); x.fillStyle = g; x.fillRect(0, 0, 128, 128) }), mk = (a, b) => { const m = new THREE.Mesh(new THREE.PlaneGeometry(a, b).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ map: t, transparent: true, depthWrite: false, toneMapped: false })); this.scene.add(m); return m }
    this.dark = mk(0.62, 0.72); this.dark.position.y = 0.012; this.shade = mk(0.13, 0.13)
  }

  /** Everything as in one row of a recording. */
  pose(row) {
    const [, x, y, th] = row, q = new THREE.Quaternion(), c = this.col.mug
    this.cart.position.set(x, y, 0); this.cart.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), th); this.at = { x, y, th }
    for (const h of this.hinges) { q.setFromAxisAngle(h.axis, row[this.col.joint[h.name]]); h.node.quaternion.copy(h.quat).multiply(q); h.node.position.copy(h.at).applyQuaternion(q).negate().add(h.at).applyQuaternion(h.quat).add(h.pos) }
    this.mug.position.set(row[c], row[c + 1], row[c + 2]); this.mug.quaternion.copy(quat(row.slice(c + 3, c + 7)))
    this.dark.position.x = x; this.dark.position.z = -y; this.dark.rotation.y = th
    const flat = Math.abs(row[c + 3] ** 2 + row[c + 6] ** 2 - 1) < 0.01, z = row[c + 2], rests = [0.75, 0.92].find((h) => Math.abs(z - h) < 0.006); this.shade.visible = flat && !!rests; this.shade.position.set(row[c], (rests ?? 0) + 0.0015, -row[c + 1])
  }

  /** 1: arms and head on the riser, as recorded; 0: as the robot comes from the maker. */
  raise(k) {
    const d = (k - 1) * this.tape.raise; this.lift.position.z = d; this.riser.visible = k > 0.02; this.riser.position.z = 0.685 * (1 - k); this.riser.scale.z = Math.max(k, 0.02)
    this.nodes.forEach((n, i) => { const b = this.tape.bodies[i]; if (this.tape.bodies[b.parent]?.name !== 'chassis') return; const h = this.hinges.find((q) => q.node === n); (h ? h.pos : n.position).z = b.pos[2] + d })
  }

  /** Another mug to look at in place of the plain one from the physics; `make` is mug() from flat/mugs.js. */
  dress(make, look) { if (!look) return; for (const o of this.mug.children) o.visible = false; const m = make(look); m.traverse((o) => { if (o.isMesh) { o.material.envMap = this.env; o.material.envMapIntensity = 0.75; o.castShadow = o.receiveShadow = true } }); this.mug.add(m) }

  /** The row `s` seconds into a recording. */
  row(tape, s) {
    const F = tape.frames, end = F.length - 1; s = Math.min(Math.max(s, F[0][0]), F[end][0]); let lo = 0, hi = end; while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (F[mid][0] <= s) lo = mid; else hi = mid }
    const a = F[lo], b = F[hi], k = Math.min(1, Math.max(0, (s - a[0]) / (b[0] - a[0] || 1))), out = a.map((v, i) => v + (b[i] - v) * k), c = this.col.mug; out[3] = a[3] + Math.atan2(Math.sin(b[3] - a[3]), Math.cos(b[3] - a[3])) * k
    const q = quat(a.slice(c + 3, c + 7)).slerp(quat(b.slice(c + 3, c + 7)), k); out.splice(c + 3, 4, q.w, q.x, q.y, q.z); return out
  }

  look(camera, from, to, fov) { camera.fov = fov; camera.position.set(from[0], from[2], -from[1]); camera.lookAt(to[0], to[2], -to[1]); camera.updateProjectionMatrix(); camera.updateMatrixWorld() }
  draw(camera = this.camera) { this.gl.render(this.scene, camera) }
}
