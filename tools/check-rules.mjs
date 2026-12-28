// Prints what src/rules.js says about homes given as JSON lines on standard input; sim/test_rules.py compares it with the simulation's own sums.
import fs from 'node:fs'
import readline from 'node:readline'
import { Ways, reach } from '../src/rules.js'

const robot = JSON.parse(fs.readFileSync(new URL('../robots/xlerobot.json', import.meta.url)))
for await (const line of readline.createInterface({ input: process.stdin })) {
  const q = JSON.parse(line)
  if (q.reach) { console.log(JSON.stringify(q.reach.map((a) => reach(robot.arm, ...a)))); continue }
  const w = new Ways(q.boxes, robot, q.higher)
  console.log(JSON.stringify({ fits: q.fits.map((a) => w.fits(...a)), routes: q.routes.map((a) => w.route(...a)?.cost ?? null) }))
}
