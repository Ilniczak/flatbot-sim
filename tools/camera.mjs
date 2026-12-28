// Takes pictures from the robot's head for sim/eyes.py: one JSON shot per line comes in, one line of base64 RGB (640 x 360) goes out.
import { createRequire } from 'node:module'
import fs from 'node:fs'
import path from 'node:path'
import readline from 'node:readline'
const { chromium } = createRequire(import.meta.url)('playwright')

const root = path.resolve(import.meta.dirname, '..'), TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.json': 'application/json', '.webp': 'image/webp', '.wasm': 'application/wasm' }
const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] }), page = await browser.newPage({ viewport: { width: 640, height: 360 } })
page.on('pageerror', (e) => console.error('page:', e.message)); await page.route('**/*', (r) => { const f = path.join(root, decodeURIComponent(new URL(r.request().url()).pathname)); return f.startsWith(root + path.sep) && fs.existsSync(f) ? r.fulfill({ body: fs.readFileSync(f), contentType: TYPES[path.extname(f)] || 'application/octet-stream' }) : r.fulfill({ status: 404 }) })
await page.goto('http://flat.invalid/' + (process.env.FLATBOT_CAMERA || 'flat/camera.html')); await page.waitForFunction('window.ready', null, { timeout: 90000 }); console.log('ready')
for await (const line of readline.createInterface({ input: process.stdin })) console.log(await page.evaluate((s) => shoot(s), JSON.parse(line)))
await browser.close()
