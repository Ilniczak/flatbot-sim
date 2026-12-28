// The robot's head camera in the invented flat; takes the picture it would see, for sim/eyes.py. Used by tools/camera.mjs, not by people.
import * as THREE from 'three'
import { Home } from './stage.js'
import { mug, thing, cloth, slab, drop } from './mugs.js'

const W = 640, H = 360, el = document.getElementById('scene'), home = new Home(el, W, H), tape = await (await fetch(new URL('tapes/carry.json', import.meta.url))).json(); await home.load(tape)
for (const m of home.lift.children) if (m.position.z > 1.05) m.visible = false          // the head itself is behind the lens
const extra = new THREE.Group(); extra.rotation.x = -Math.PI / 2; home.scene.add(extra)
const shine = (o) => o.traverse((k) => { if (k.isMesh) for (const m of [k.material].flat()) { m.envMap = home.env; m.envMapIntensity = 0.75 } })
let things = [], other, raw = new Uint8Array(W * H * 4), rgb = new Uint8Array(W * H * 3)

/** Points the camera from the neck, `pan` and `tilt` being its aiming error. */
export function aim(s, camera, raise) {
  const [, x, y, th] = s.frame; camera.fov = s.fov ?? 43.3; camera.position.set(x + Math.cos(th) * 0.127, 1.171 + raise, -(y + Math.sin(th) * 0.127)); camera.lookAt(s.at[0], s.at[2], -s.at[1]); camera.rotateY(s.pan ?? 0); camera.rotateX(s.tilt ?? 0); camera.updateProjectionMatrix(); camera.updateMatrixWorld()
}

/** Things on the table, another surface over it, or another table in front of the real one: only for the pictures the networks learn from. */
function lay({ clutter = [], cloth: over, slab: instead }) {
  for (const o of things) drop(o)
  things = clutter.map(([kind, x, y, z, turn, scale, ...color]) => { const o = thing(kind, color); o.position.set(x, y, z); o.rotation.z = turn; o.scale.setScalar(scale); return o })
  if (over) things.push(cloth(over)); if (instead) things.push(slab(instead)); for (const o of things) { shine(o); extra.add(o) }
}

/** shot: frame (a row like those in tapes/carry.json), at (what the neck points the camera at, in the physics' x y z), and optionally fov, pan, tilt (aiming error), raise, light, sky, mug, absent (no mug), clutter ([kind, x, y, z, turn, scale, r, g, b] each), cloth and slab (see mugs.js). */
window.shoot = (s) => {
  home.pose(s.frame); aim(s, home.eye, s.raise ?? tape.raise)
  if (other) drop(other); other = s.mug ? mug(s.mug) : null; for (const o of home.mug.children) o.visible = !s.mug; if (other) { other.traverse((o) => { if (o.isMesh) { o.material.envMap = home.env; o.material.envMapIntensity = 0.75; o.castShadow = o.receiveShadow = true } }); home.mug.add(other) }
  lay(s); home.mug.visible = !s.absent; if (s.absent) home.shade.visible = false
  home.sun.intensity = 1.9 * (s.light ?? 1.7) / 1.7; for (const m of home.mats) m.lightMapIntensity = 1.25 * Math.PI * 0.86 * (0.6 + 0.4 * (s.sky ?? 0.62) / 0.62)
  home.draw(home.eye); const g = home.gl.getContext(); g.readPixels(0, 0, W, H, g.RGBA, g.UNSIGNED_BYTE, raw)
  for (let j = 0, q = 0; j < H; j++) for (let i = 0, p = (H - 1 - j) * W * 4; i < W; i++, p += 4) { rgb[q++] = raw[p]; rgb[q++] = raw[p + 1]; rgb[q++] = raw[p + 2] }
  let t = ''; for (let i = 0; i < rgb.length; i += 32766) t += btoa(String.fromCharCode.apply(null, rgb.subarray(i, i + 32766))); return t
}
window.ready = true
