// The film, one frame at a time: window.frame(seconds) draws the picture, window.speak('pl' | 'en') lays the words over it. See film.mjs.
// What the robot does comes from recordings (tapes/); only the cameras, the lifting of the arms on the riser and the words are made here.
import * as THREE from 'three'
import { Home } from './stage.js'
import { mug } from './mugs.js'

const here = (f) => new URL(f, import.meta.url).href
const read = async (f) => (await fetch(here(f))).json(), [carry, low, tip, scores] = await Promise.all(['tapes/carry.json', 'tapes/low/low.json', 'tapes/tip.json', 'scores.json'].map(read))
const W = 1920, H = 1080, over = document.getElementById('over'), home = new Home(document.getElementById('scene'), W, H); await home.load(carry); home.dress(mug, carry.mug); await document.fonts.load('600 40px B'); await document.fonts.load('400 40px T')
const pictures = Object.fromEntries(await Promise.all(carry.looks.map(async (l) => { const i = new Image(); i.src = here('tapes/' + l.file); await i.decode(); return [l.file, i.src] })))
const smooth = (k) => { k = Math.min(1, Math.max(0, k)); return k * k * (3 - 2 * k) }, mix = (a, b, k) => a.map((v, i) => v + (b[i] - v) * k), when = (name) => carry.log.find(([, n]) => n.startsWith(name))[0]

// ---- what happens when: [film seconds, seconds of the recording], straight lines in between
const T0 = when('look for mug'), T1 = when('close in on table'), T2 = when('grasp'), T3 = when('lift'), T4 = when('drive to island'), T5 = when('close in on island'), T6 = when('put down'), T7 = when('back away from island'), END = carry.frames.at(-1)[0]
const A = 5.5, B = A + 8.5, C = B + 6, D = C + 9, run = [[D, 0], [D + 4, T0 - 1], [D + 5, T0], [D + 8, T0 + 0.6], [D + 10, T1], [D + 13, T2], [D + 17, T3], [D + 18.5, T4], [D + 22, T5 - 1], [D + 25, T6], [D + 29.5, T7], [D + 31.5, END]], E = D + 33, F = E + 7.5
window.length = F + 5.5
const clock = (list, t) => { if (t <= list[0][0]) return list[0][1]; for (let i = 1; i < list.length; i++) if (t <= list[i][0]) { const [a, u] = list[i - 1], [b, v] = list[i]; return u + (v - u) * (t - a) / (b - a) } return list.at(-1)[1] }

// ---- cameras: [film seconds, from, to, field of view], eased from one to the next; a repeated time is a cut
const cams = [
  [0, [1.2, -9.2, 7.6], [4.2, 3.3, 0.5], 33], [A, [4.6, -8.6, 6.4], [4.4, 3.2, 0.5], 32],
  [A, [2.0, -0.9, 3.1], [4.7, 3.0, 0.5], 40], [B, [3.0, 0.9, 2.2], [5.3, 4.0, 0.8], 38],
  [B, [3.55, 2.9, 1.65], [5.2, 4.1, 0.95], 34], [C, [3.75, 3.0, 1.45], [5.2, 4.1, 0.95], 30],
  [D, [2.0, -0.9, 3.1], [4.6, 2.8, 0.5], 40], [D + 5, [3.7, 1.9, 2.1], [5.7, 4.2, 0.8], 36], [D + 10, [4.1, 2.35, 1.75], [5.8, 4.2, 0.85], 34],
  [D + 11, [4.25, 2.5, 1.7], [5.8, 4.2, 0.86], 33],
  [D + 11, [7.75, 3.35, 1.62], [5.85, 4.18, 0.9], 34], [D + 17, [7.35, 3.5, 1.42], [5.9, 4.2, 0.9], 30], [D + 18.5, [7.5, 3.4, 1.5], [5.7, 4.15, 0.9], 34],
  [D + 18.5, [4.6, 1.2, 2.3], [4.4, 3.8, 0.6], 40], [D + 22, [4.6, 1.5, 2.1], [2.9, 4.0, 0.75], 36],
  [D + 22, [4.6, 4.75, 1.55], [2.65, 4.1, 0.9], 34], [D + 29.5, [4.2, 4.85, 1.42], [2.62, 4.2, 0.93], 32], [E, [4.7, 4.7, 1.6], [2.7, 4.0, 0.85], 38],
  [E, [4.6, -8.6, 6.4], [4.4, 3.2, 0.5], 32], [F + 5.5, [6.6, -8.8, 7.0], [4.3, 3.2, 0.5], 32],
]
function camera(t) { let i = cams.findLastIndex((c) => c[0] <= t); i = Math.max(0, Math.min(i, cams.length - 2)); const a = cams[i], b = cams[i + 1][0] > a[0] ? cams[i + 1] : a, k = b === a ? 0 : smooth((t - a[0]) / (b[0] - a[0])); home.look(home.camera, mix(a[1], b[1], k), mix(a[2], b[2], k), a[3] + (b[3] - a[3]) * k) }

// ---- the pull: both arms out, as the left one was with the mug lifted
const arrow = new THREE.Group(), orange = new THREE.MeshBasicMaterial({ color: 0xe8542f, toneMapped: false }); { const a = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.3, 16).rotateZ(Math.PI / 2), orange), b = new THREE.Mesh(new THREE.ConeGeometry(0.035, 0.09, 24).rotateZ(-Math.PI / 2), orange); a.position.x = 0.17; b.position.x = 0.36; arrow.add(a, b) } home.scene.add(arrow); arrow.visible = false
const reach = home.row(carry, T3 + 0.6), spot = { x: 4.0, y: 2.3 }, m0 = home.col.mug
for (const k of ['pan', 'lift', 'elbow', 'wrist', 'roll', 'jaw']) reach[home.col.joint['right_' + k]] = (k === 'pan' ? -1 : 1) * reach[home.col.joint['left_' + k]]
const held = (() => { const [, x, y, th] = reach, c = Math.cos(-th), s = Math.sin(-th), u = reach[m0] - x, v = reach[m0 + 1] - y, q = new THREE.Quaternion(reach[m0 + 4], reach[m0 + 5], reach[m0 + 6], reach[m0 + 3]).premultiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -th)); return { at: new THREE.Vector3(c * u - s * v, s * u + c * v, reach[m0 + 2]), q } })()
function pulled(track, s, ballast) {
  const i = Math.min(track.length - 1, Math.max(0, track.findLastIndex((r) => r[0] <= s))), r = track[i], n = track[Math.min(track.length - 1, i + 1)], k = n[0] > r[0] ? Math.min(1, Math.max(0, (s - r[0]) / (n[0] - r[0]))) : 0, p = new THREE.Vector3(...mix(r.slice(1, 4), n.slice(1, 4), k)), q = new THREE.Quaternion(r[5], r[6], r[7], r[4]).slerp(new THREE.Quaternion(n[5], n[6], n[7], n[4]), k)
  const row = [...reach]; row[1] = spot.x; row[2] = spot.y; row[3] = 0; home.pose(row); home.cart.position.set(spot.x + p.x, spot.y + p.y, p.z); home.cart.quaternion.copy(q); home.mug.position.copy(held.at).applyQuaternion(q).add(home.cart.position); home.mug.quaternion.copy(q).multiply(held.q); home.shade.visible = false; const lean = 2 * Math.asin(Math.min(1, Math.hypot(q.x, q.y))); home.dark.visible = lean < 0.12; home.ballast.visible = ballast
  const a = new THREE.Vector3(0.17, 0, 1.2).applyQuaternion(q).add(home.cart.position); arrow.position.set(a.x, a.z, -a.y); arrow.visible = s > 0.35 && s < 1.5 && lean < 0.7
}

let now = 0, tapeAt = null
window.frame = (t) => {
  now = t; tapeAt = null; arrow.visible = false; home.dark.visible = true; home.ballast.visible = true; home.gl.setScissorTest(false); home.gl.setViewport(0, 0, W, H); home.camera.aspect = W / H
  if (t >= C && t < D) {                                                // two robots side by side, one after the other into the same picture
    home.raise(1); const s = t - C - 1.6 > 0 ? Math.min((t - C - 1.6) * 0.5, 3.1) : 0; home.gl.setScissorTest(true); home.camera.aspect = W / 2 / H
    for (const [i, track] of [tip.without, tip.with].entries()) { home.gl.setViewport(i * W / 2, 0, W / 2, H); home.gl.setScissor(i * W / 2, 0, W / 2, H); pulled(track, s, i === 1); home.look(home.camera, [4.0, -1.75, 1.5], [4.45, 2.3, 0.42], 31); home.draw() }
    return
  }
  if (t < A) { home.raise(0); home.pose(home.row(low, 0)) }
  else if (t < B) { home.raise(0); tapeAt = clock([[A, 0], [A + 5, low.frames.at(-1)[0]]], t); home.pose(home.row(low, tapeAt)) }
  else if (t < C) { home.raise(smooth((t - B - 1.2) / 2.6)); home.pose(home.row(low, 1e9)); home.ballast.visible = false }
  else { home.raise(1); tapeAt = clock(run, Math.min(t, E)); home.pose(home.row(carry, tapeAt)) }
  if (t < C) home.ballast.visible = false
  camera(t); home.draw()
}

// ---- the words
const good = scores.with_riser, bad = scores.stock
const WORDS = {
  pl: { speed: (n) => `${n}× szybciej`, slow: '2× wolniej', saw: 'Obraz z kamery robota', mugSeen: 'Znaleziony kubek', edge: 'Znaleziona krawędź blatu', without: 'Bez obciążnika', with: '7 kg nisko z tyłu', say: [
    [0.5, A - 0.2, 'Czy robot da sobie radę w tym mieszkaniu?', 'Sprawdzone w symulacji fizyki, zanim ktokolwiek kupi robota. Mieszkanie jest wymyślone.'],
    [A + 0.3, A + 4.7, 'Zadanie: przenieść kubek ze stołu na wyspę', 'Na początek ramiona na fabrycznej wysokości.'],
    [A + 5, B - 0.1, `Nie wyszło ani razu: ${bad.worked} z ${bad.trials} prób`, 'Z tej wysokości ramię nie obsłuży i stołu, i wyspy. Program sam to wylicza i przerywa.'],
    [B + 0.4, C - 0.2, 'Ramiona i głowa idą 13 cm w górę', 'Podwyższenie jest zaprojektowane do druku 3D. Jeszcze go nie wydrukowano.'],
    [C + 0.3, D - 0.2, 'Wyżej znaczy mniej stabilnie', 'Ktoś ciągnie robota do przodu z siłą ok. 1 kg. Masy części są przyjęte, nie zważone.'],
    [D + 0.4, D + 4.6, 'Druga próba, po obu poprawkach', 'Robot dostaje plan mieszkania i sam wybiera drogę.'],
    [D + 5, D + 9.8, 'Szuka kubka na obrazie z kamery', 'Sieci uczyły się na zupełnie innym mieszkaniu.'],
    [D + 10.2, D + 17.2, 'Podjeżdża i chwyta', 'Po drodze sprawdza na obrazie, gdzie jest krawędź stołu.'],
    [D + 18.6, D + 22, 'Jedzie do wyspy z kubkiem w dłoni'],
    [D + 22.4, D + 29.4, 'Odstawia kubek na blat', 'Blat jest na wysokości 92 cm.'],
    [E + 0.3, F - 0.2, `Udało się ${good.worked} z ${good.trials} prób`, 'Za każdym razem inny kubek, inne miejsce i inne błędy pomiarów.', 1],
    [F + 0.1, F + 99, 'To na razie symulacja', 'Prawdziwego robota jeszcze nie ma.\nProjekt i symulacja: *Dominik Ilnicki / Ilniczak*\nModel robota: XLeRobot (Vector-Wangel/XLeRobot), licencja Apache 2.0, zmieniony.', 1]] },
  en: { speed: (n) => `${n}× speed`, slow: 'Half speed', saw: 'From the robot’s camera', mugSeen: 'Mug found', edge: 'Edge of the worktop found', without: 'No ballast', with: '7 kg low at the back', say: [
    [0.5, A - 0.2, 'Could a robot cope with this flat?', 'Tested in a physics simulation before anyone buys a robot. The flat is invented.'],
    [A + 0.3, A + 4.7, 'The job: carry a mug from the table to the island', 'First with the arms at the height they come at.'],
    [A + 5, B - 0.1, `It never worked: ${bad.worked} of ${bad.trials} trials`, 'From this height the arm cannot reach both the table and the island. The program works that out and stops.'],
    [B + 0.4, C - 0.2, 'Arms and head go up by 13 cm', 'The riser is designed for 3D printing. It has not been printed yet.'],
    [C + 0.3, D - 0.2, 'Higher means less stable', 'Something pulls the robot forward with about 1 kg of force. The masses are assumed, not weighed.'],
    [D + 0.4, D + 4.6, 'Second try, with both changes', 'The robot is given a plan of the flat and picks its own way.'],
    [D + 5, D + 9.8, 'It looks for the mug in its camera picture', 'The networks were trained on an entirely different flat.'],
    [D + 10.2, D + 17.2, 'It moves in and takes hold', 'On the way it checks in the picture where the edge of the table is.'],
    [D + 18.6, D + 22, 'Off to the island, mug in hand'],
    [D + 22.4, D + 29.4, 'It puts the mug down', 'The worktop is 92 cm high.'],
    [E + 0.3, F - 0.2, `${good.worked} of ${good.trials} trials worked`, 'Each with another mug, another place and other measuring errors.', 1],
    [F + 0.1, F + 99, 'So far this is a simulation', 'There is no real robot yet.\nProject and simulation: *Dominik Ilnicki / Ilniczak*\nRobot model: XLeRobot (Vector-Wangel/XLeRobot), Apache License 2.0, modified.', 1]] },
}
const esc = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;')
window.speak = (lang) => {
  const w = WORDS[lang], t = now, out = []; let wide = false; const show = (a, b) => Math.min(1, Math.max(0, (t - a) / 0.3), 1) * Math.min(1, Math.max(0, (b - t) / 0.3)), fade = (v) => `opacity:${v.toFixed(3)}`
  if (t >= C && t < D) { out.push('<div class="split"></div>'); wide = true; [w.without, w.with].forEach((s, i) => out.push(`<div class="half" style="left:${480 + i * 960}px">${s}</div>`)) }
  if (t >= C && t < D) out.push(`<div class="tag">${w.slow}</div>`)
  if (tapeAt !== null && t < E - 1.5) { const list = t < B ? [[A, 0], [A + 5, low.frames.at(-1)[0]]] : run, i = list.findIndex(([a]) => a > t), n = i > 0 ? Math.round((list[i][1] - list[i - 1][1]) / (list[i][0] - list[i - 1][0])) : 0; if (n > 1) out.push(`<div class="tag">${w.speed(n)}</div>`) }
  if (tapeAt !== null && t > D + 5) { const l = carry.looks.findLast((q) => q.at <= tapeAt + 0.02); if (l && t < D + 28 && (tapeAt < T3 || tapeAt > T5)) out.push(`<div class="saw"><svg viewBox="0 0 640 360"><image href="${pictures[l.file]}" width="640" height="360"/>${l.points.map(([x, y]) => `<circle cx="${x}" cy="${y}" r="${l.edge ? 4 : 7}" fill="#ffb020" stroke="#1b2a33" stroke-width="2"/>`).join('')}</svg><p>${w.saw}. ${l.edge ? w.edge : w.mugSeen}</p></div>`) }
  for (const [a, b, head, sub, big] of w.say) { const v = show(a, b); if (v > 0) out.push(`<div class="say${big ? ' big' : wide ? ' wide' : ''}" style="${fade(v)}"><b>${esc(head)}</b>${sub ? `<span>${esc(sub).replace(/\n/g, '<br>').replace(/\*(.+?)\*/g, '<strong>$1</strong>')}</span>` : ''}</div>`) }
  document.documentElement.lang = lang; over.innerHTML = out.join('')
}
window.ready = true
