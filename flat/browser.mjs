// A browser without a window that sees this folder's project and nothing else. Used by film.mjs.
import { createRequire } from 'node:module'
import fs from 'node:fs'
import path from 'node:path'
const { chromium } = createRequire(import.meta.url)('playwright'), root = path.resolve(import.meta.dirname, '..'), TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.json': 'application/json', '.png': 'image/png', '.jpg': 'image/jpeg', '.woff2': 'font/woff2' }
export async function open(url, width, height) {
  const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] }), page = await browser.newPage({ viewport: { width, height } }); page.on('pageerror', (e) => console.error('page:', e.message)); page.on('console', (m) => { if (m.type() === 'error') console.error('page:', m.text()) })
  await page.route('**/*', (r) => { const f = path.join(root, decodeURIComponent(new URL(r.request().url()).pathname)); return f.startsWith(root + path.sep) && fs.existsSync(f) ? r.fulfill({ body: fs.readFileSync(f), contentType: TYPES[path.extname(f)] || 'application/octet-stream' }) : r.fulfill({ status: 404 }) })
  await page.goto('http://flat.invalid/' + url); await page.waitForFunction('window.ready', null, { timeout: 120000 }); return { browser, page }
}
