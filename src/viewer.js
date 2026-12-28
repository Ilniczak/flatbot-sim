// The flat with a robot whose every movement was computed by the physics engine beforehand. This file only shows it.
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { Home } from '../flat/stage.js'
import { mug } from '../flat/mugs.js'

export class Viewer extends Home {
  constructor(canvas, stage) {
    super(canvas, stage.clientWidth, stage.clientHeight); this.stage = stage; this.gl.setPixelRatio(Math.min(devicePixelRatio, 2)); this.view = 'whole'; this.where = { x: 0, y: 0, th: 0 }
    const o = this.orbit = new OrbitControls(this.camera, canvas); o.enableDamping = true; o.enablePan = false; o.minPolarAngle = 0.35; o.maxPolarAngle = 1.35; o.minDistance = 1.2; o.maxDistance = 24
    new ResizeObserver(() => this.size()).observe(stage); this.size()
  }

  async load(tape) { await super.load(tape); this.dress(mug, tape.mug); this.head = this.lift.children.filter((m) => m.position.z > 1.05) }

  size() {
    const w = this.stage.clientWidth, h = this.stage.clientHeight; if (!w || !h) return; this.gl.setSize(w, h, false)
    for (const c of [this.camera, this.eye]) { c.aspect = w / h; c.updateProjectionMatrix() } if (this.view === 'whole') this.setView('whole')
  }

  /** whole: all of the flat; follow: beside the robot; eye: from its head. */
  setView(v) {
    this.view = v; this.orbit.enabled = v !== 'eye'; this.camera.fov = 32; this.camera.updateProjectionMatrix(); if (v === 'eye') return
    const to = v === 'whole' ? new THREE.Vector3(4.3, 0.3, -3.1) : this.spot(), far = v === 'whole' ? Math.max(12.5, 18 / this.camera.aspect) : 4.6, dir = v === 'whole' ? new THREE.Vector3(-0.12, 0.62, 0.78) : new THREE.Vector3(-0.55, 0.5, 0.67)
    this.orbit.target.copy(to); this.camera.position.copy(to).addScaledVector(dir.normalize(), far); this.orbit.update()
  }

  spot() { return new THREE.Vector3(this.where.x, 0.75, -this.where.y) }
  turn(a, b) { const s = new THREE.Spherical().setFromVector3(this.camera.position.clone().sub(this.orbit.target)); s.theta += a; s.phi = Math.min(1.35, Math.max(0.35, s.phi + b)); this.camera.position.setFromSpherical(s).add(this.orbit.target) }

  /** Put everything where it was `s` seconds into the recording. */
  seek(s) { const row = this.row(this.tape, s); this.pose(row); this.grip = row[this.col.grip]; this.where = { x: row[1], y: row[2], th: row[3] } }

  /** Draws one picture. */
  show() {
    const eye = this.view === 'eye'; for (const m of this.head) m.visible = !eye
    if (eye) {                                                          // the neck looks ahead, and at the mug once it is near
      const { x, y, th } = this.where, c = Math.cos(th), s = Math.sin(th), h = 1.171 + this.tape.raise, from = [x + c * 0.127, y + s * 0.127, h], m = this.mug.position, k = Math.min(1, Math.max(0, (1.8 - Math.hypot(m.x - x, m.y - y)) / 0.6))
      const ahead = [x + c * 1.127, y + s * 1.127, h - 0.75], to = ahead.map((a, i) => a + ([m.x, m.y, m.z][i] - a) * k); this.look(this.eye, from, to, 50); return this.draw(this.eye)
    }
    if (this.view === 'follow') { const go = this.spot().sub(this.orbit.target); this.orbit.target.add(go); this.camera.position.add(go) }
    this.orbit.update(); this.draw()
  }
}
