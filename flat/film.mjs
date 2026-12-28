// Draws the film: node flat/film.mjs FOLDER [frames per second] [part] [parts]   or, for single pictures, node flat/film.mjs FOLDER at 3 12.5 40
import fs from 'node:fs'
import { open } from './browser.mjs'
const [dir, a = '30', part = '0', parts = '1', ...rest] = process.argv.slice(2), { browser, page } = await open('flat/film.html', 1920, 1080); fs.mkdirSync(dir, { recursive: true })
const shoot = async (t, name) => { await page.evaluate((t) => window.frame(t), t); for (const l of ['pl', 'en']) { await page.evaluate((l) => speak(l), l); await page.screenshot({ path: `${dir}/${l}_${name}.jpg`, type: 'jpeg', quality: 94 }) } }
if (a === 'at') for (const t of [part, parts, ...rest].map(Number)) await shoot(t, t)
else { const n = Math.floor(await page.evaluate(() => window.length) * a); for (let i = +part; i < n; i += +parts) if (!fs.existsSync(`${dir}/en_${String(i).padStart(5, '0')}.jpg`)) await shoot(i / a, String(i).padStart(5, '0')) }
await browser.close()
