// The drawn flat in 3D, with the same robot as on the front page. Walls are seen from inside only, so the near ones never hide the room.
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { Home, LOOKS, canvas } from '../flat/stage.js'
import { mug } from '../flat/mugs.js'
import { HIGH, KINDS, find, heading, solids } from './plan.js'

export class Model extends Home {
  constructor(el, stage) {
    super(el, stage.clientWidth || 1, stage.clientHeight || 1); this.stage = stage; this.gl.setPixelRatio(Math.min(devicePixelRatio, 2)); this.scene.add(new THREE.HemisphereLight(0xffffff, 0xd8c9b2, 2.3)); this.sun.shadow.mapSize.set(2048, 2048)
    this.box = new THREE.BoxGeometry(1, 1, 1); this.fixed = new THREE.Group(); this.scene.add(this.fixed); this.mats = {}; this.camera.fov = 32
    const o = this.orbit = new OrbitControls(this.camera, el); o.enablePan = false; o.minPolarAngle = 0.2; o.maxPolarAngle = 1.4; o.minDistance = 1.5; o.maxDistance = 40; o.addEventListener('change', () => this.ask())
    new ResizeObserver(() => { const w = stage.clientWidth, h = stage.clientHeight; if (!w || !h) return; this.gl.setSize(w, h, false); this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); if (!this.moved) this.frame(); this.ask() }).observe(stage)
    o.addEventListener('start', () => (this.moved = true))
  }

  async load(tape) { this._robot(tape); this._under(); this.dress(mug, tape.mug); this.rest = tape.frames[0]; if (this.plan) this.show(this.plan) }
  ask() { if (!this.due) this.due = requestAnimationFrame(() => { this.due = 0; this.draw() }) }

  mat(look, color) {
    return this.mats[look + color] ??= (() => { const L = LOOKS[look], m = new THREE.MeshStandardMaterial({ color, roughness: L.rough, map: L.draw ? canvas(512, Math.round(512 * L.size[1] / L.size[0]), L.draw) : null }); return m })()
  }
  // A block whose texture keeps its true size.
  block([x0, x1, y0, y1, z0, z1], look, color) {
    const s = [x1 - x0, z1 - z0, y1 - y0], g = this.box.clone(), uv = g.attributes.uv, n = g.attributes.normal, size = LOOKS[look].size ?? [1, 1], long = s[0] >= s[2]
    for (let i = 0; i < uv.count; i++) { let [a, b] = Math.abs(n.getX(i)) > 0.5 ? [s[2], s[1]] : Math.abs(n.getY(i)) > 0.5 ? [s[0], s[2]] : [s[0], s[1]], u = uv.getX(i) * a, v = uv.getY(i) * b; if (Math.abs(n.getY(i)) > 0.5 && !long) [u, v] = [v, u]; uv.setXY(i, u / size[0], v / size[1]) }
    const m = new THREE.Mesh(g, this.mat(look, color)); m.scale.set(...s); m.position.set((x0 + x1) / 2, (z0 + z1) / 2, -(y0 + y1) / 2); m.castShadow = m.receiveShadow = true; this.fixed.add(m)
  }

  show(p) {
    this.plan = p; for (const o of this.fixed.children) o.geometry.dispose(); this.fixed.clear(); const { w, d } = p.room
    this.block([0, w, 0, d, -0.06, 0], 'floor', '#c79a66')
    for (const [len, x, z, turn] of [[w, w / 2, -d, 0], [w, w / 2, 0, Math.PI], [d, 0, -d / 2, Math.PI / 2], [d, w, -d / 2, -Math.PI / 2]]) { const m = new THREE.Mesh(new THREE.PlaneGeometry(len, HIGH), this.mat('paint', '#e9e2d6')); m.position.set(x, HIGH / 2, z); m.rotation.y = turn; m.receiveShadow = true; this.fixed.add(m) }
    for (const it of p.items) for (const b of solids(it)) { const K = KINDS[it.kind]; this.block(it.kind === 'wall' ? [...b.slice(0, 5), Math.min(b[5], 1.2)] : b, K.look, K.color) }
    const far = Math.hypot(w, d) / 2 + 1, c = this.sun.shadow.camera; this.sun.position.set(w / 2 - 3.5, 9, -d / 2 + 6); this.sun.target.position.set(w / 2, 0, -d / 2); Object.assign(c, { left: -far, right: far, top: far, bottom: -far, near: 0.5, far: 14 + far }); c.updateProjectionMatrix()
    if (this.rest) {
      const R = find(p, 'robot'), T = find(p, 'table'), row = [...this.rest], k = this.col.mug; row[1] = R.x + R.w / 2; row[2] = R.y + R.d / 2; row[3] = heading(R.turn); row[k] = T.x + 0.13; row[k + 1] = T.y + T.at; row[k + 2] = T.h
      this.pose(row); this.raise(p.raise / this.tape.raise); this.shade.visible = true; this.shade.position.y = T.h + 0.0015
    }
    const key = w + 'x' + d; if (key !== this.key) { this.key = key; if (!this.moved) this.frame(); else this.orbit.target.set(w / 2, 0.5, -d / 2) } this.orbit.update(); this.ask()
  }
  frame() { if (!this.plan) return; const { w, d } = this.plan.room, a = this.camera.aspect || 1, far = Math.max(d * 0.75 + 1.6, (w + 0.8) / a) / (2 * Math.tan(16 * Math.PI / 180)) + d / 2; this.orbit.target.set(w / 2, 0.5, -d / 2); this.camera.position.set(w / 2, 0.5 + far * 0.72, -d / 2 + far * 0.7); this.orbit.update() }
  turn(a, b) { const s = new THREE.Spherical().setFromVector3(this.camera.position.clone().sub(this.orbit.target)); s.theta += a; s.phi = Math.min(1.4, Math.max(0.2, s.phi + b)); this.camera.position.setFromSpherical(s).add(this.orbit.target); this.moved = true; this.orbit.update(); this.ask() }
}
