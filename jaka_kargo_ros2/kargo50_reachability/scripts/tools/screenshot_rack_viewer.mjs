// Screenshots of a reachability viewer (headless Chromium, software WebGL).
// Needs `npm i playwright-core` next to this file, and either the Chromium build matching that playwright-core
// (`npx playwright install chromium`) or any Chromium given as CHROMIUM_PATH=/path/to/chrome.
// Usage: node <this> <viewer.html> <output prefix>
import { chromium } from "playwright-core";
const [, , html, out, ...views] = process.argv;
const browser = await chromium.launch({ headless: true, ...(process.env.CHROMIUM_PATH ? { executablePath: process.env.CHROMIUM_PATH } : {}),
  args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--allow-file-access-from-files"] });
const page = await browser.newPage({ viewport: { width: 1600, height: 1000 }, deviceScaleFactor: 1 });
page.on("console", m => { if (["error", "warning"].includes(m.type())) console.log("console", m.type(), m.text()); });
page.on("pageerror", e => console.log("pageerror", e.message));
await page.goto("file://" + html);
await page.waitForFunction(() => window.__ready === true, null, { timeout: 240000 });
for (const v of views) {                       // plain views
  await page.evaluate(v => window.setView(v), v); await page.waitForTimeout(2500);
  await page.screenshot({ path: `${out}_${v}.png` }); console.log("shot", v);
}
await page.evaluate(() => window.setView("iso"));
await page.click("#c_both");                   // envelope off: bays + rack + robot
await page.waitForTimeout(2000);
await page.screenshot({ path: `${out}_bays.png` }); console.log("shot bays");
await page.click("#c_ghosts"); await page.click("#c_rack"); await page.waitForTimeout(2000);
await page.screenshot({ path: `${out}_deepest-poses.png` }); console.log("shot deepest poses");
await page.click("#c_ghosts"); await page.click("#c_rack");
const keys = await page.$$eval("#table tr.pick", rs => rs.map(r => r.dataset.key));
console.log("pickable rows:", keys.join(","));
await page.click(`#table tr.pick[data-key="${keys[Math.min(2, keys.length - 1)]}"]`); await page.waitForTimeout(1500);
console.log("row:", await page.evaluate(() => document.getElementById("pose_title").textContent));
await page.screenshot({ path: `${out}_row-pose.png` });
await page.mouse.click(860, 470); await page.waitForTimeout(1500);   // click a bay surface
console.log("click:", await page.evaluate(() => document.getElementById("pose_title").textContent + " | " +
  document.getElementById("pose_body").innerText.split("\n").slice(0, 5).join(" | ")));
await page.screenshot({ path: `${out}_click.png` });
await browser.close();
