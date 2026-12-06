// Screenshots of a reachability viewer (headless Chromium, software WebGL).
// Needs `npm i playwright-core` next to this file, and either the Chromium build matching that playwright-core
// (`npx playwright install chromium`) or any Chromium given as CHROMIUM_PATH=/path/to/chrome.
// Usage: node <this> <viewer.html> <output prefix>
import { chromium } from "playwright-core";
const [, , html, out] = process.argv;
const browser = await chromium.launch({ headless: true, ...(process.env.CHROMIUM_PATH ? { executablePath: process.env.CHROMIUM_PATH } : {}),
  args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--allow-file-access-from-files"] });
const page = await browser.newPage({ viewport: { width: 1600, height: 1000 }, deviceScaleFactor: 1 });
page.on("console", m => { if (["error", "warning"].includes(m.type())) console.log("console", m.type(), m.text()); });
page.on("pageerror", e => console.log("pageerror", e.message));
await page.goto("file://" + html);
await page.waitForFunction(() => window.__ready === true, null, { timeout: 240000 });
const n = await page.$$eval("#seg button", b => b.length);
for (let i = 0; i < n; i++) {
  await page.click(`#seg button:nth-child(${i + 1})`); await page.waitForTimeout(2500);
  await page.screenshot({ path: `${out}_gap${i}.png` }); console.log("gap", i);
}
await page.click("#seg button:nth-child(2)"); await page.waitForTimeout(1000);
await page.click("#c_ghosts"); await page.click("#c_rack"); await page.waitForTimeout(2000);
await page.screenshot({ path: `${out}_ghosts.png` }); await page.click("#c_ghosts"); await page.click("#c_rack");
await page.click(`#table tr.pick[data-key="bay0"]`); await page.waitForTimeout(1500);
console.log("row:", await page.evaluate(() => document.getElementById("pose_title").textContent));
await page.screenshot({ path: `${out}_row.png` });
await page.click("#seg button:nth-child(1)"); await page.waitForTimeout(2000);   // same bay, other gap: pose follows
console.log("row after switch:", await page.evaluate(() => document.getElementById("pose_title").textContent));
await page.screenshot({ path: `${out}_row_gap0.png` });
await page.evaluate(() => window.setView("side")); await page.waitForTimeout(2000);
await page.screenshot({ path: `${out}_side.png` });
await page.evaluate(() => window.setView("iso")); await page.waitForTimeout(1500);
await page.click("#seg button:nth-child(2)"); await page.waitForTimeout(1500); await page.mouse.click(610, 520); await page.waitForTimeout(1500);
console.log("click:", await page.evaluate(() => document.getElementById("pose_title").textContent + " | " +
  document.getElementById("pose_body").innerText.split("\n").slice(0, 4).join(" | ")));
await page.screenshot({ path: `${out}_click.png` });
await browser.close();
