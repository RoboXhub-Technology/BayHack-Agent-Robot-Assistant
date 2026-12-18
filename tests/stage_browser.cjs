"use strict";
// Optional Playwright regression, from the repository root. No camera or server needed.
// python -c "from pathlib import Path; from bayhack.stage import render; Path('.runtime').mkdir(exist_ok=True); Path('.runtime/test-live.html').write_bytes(render(camera=True))"
// node tests/stage_browser.cjs .runtime/test-live.html
// Set BAYHACK_CHROMIUM to a system Chrome path if not using Playwright's Chromium.
const { chromium } = require("playwright");
const assert = require("node:assert/strict");
const fs = require("node:fs/promises");

async function test(browser, html) {
  const page = await browser.newPage({viewport:{width:1280, height:720}, serviceWorkers:"block"});
  page.setDefaultTimeout(5000);
  const errors = [];
  page.on("pageerror", e => errors.push(e.message));
  const root = "http://127.0.0.1:38085/preview/";
  // Two distinctive patches survive mild dimming. A generic bright placeholder won't pass.
  const jpg = await page.evaluate(() => {
    const canvas = document.createElement("canvas");
    canvas.width = 640;
    canvas.height = 480;
    const c = canvas.getContext("2d");
    c.fillStyle = "#ff1920";
    c.fillRect(0,0,320,480);
    c.fillStyle = "#10ff20";
    c.fillRect(320,0,320,480);
    return canvas.toDataURL("image/jpeg").split(",")[1];
  });
  await page.addInitScript(() => {
    window.cameraVisible = () => {
      const canvas = document.querySelector("#palm");
      if (!canvas || !canvas.width || !canvas.height) return false;
      const c = canvas.getContext("2d");
      const pixel = x => c.getImageData(canvas.width*x,canvas.height*.8,1,1).data;
      const left = pixel(.1), right = pixel(.9);
      return left[0]-left[1]>65 && right[1]-right[0]>65;
    };
  });

  let state = "once", id = 0, depth = 510;
  const seen = new Set();
  await page.route("**/*", async route => {
    const req = route.request();
    if (req.url() === root) return route.fulfill({contentType:"text/html; charset=utf-8", body:html});
    if (req.url() !== root+"frame") {
      errors.push("Unexpected request "+req.url());
      return route.abort();
    }
    seen.add(req.headers()["x-last-frame"]);
    if (state === "fail") {
      state = "gap";
      return route.abort("failed");
    }
    if (state === "gap") return route.fulfill({status:204});
    if (state === "once") state = "gap";
    const ms = Math.floor(performance.now());
    const packet = {
      id:++id, ms, hand_ms:ms, delay:5, width:640, height:480, jpg,
      palm:[.65,.42,depth], wrist:[.61,.58,depth+5], points:null
    };
    return route.fulfill({json:packet});
  });
  const waitImage = () => page.waitForFunction(() => window.cameraVisible());
  const waitBlank = () => page.waitForFunction(() => !window.cameraVisible());
  const count = () => page.textContent("#count");
  async function checkGap(duration) {
    // Sample every displayed frame so even a one-frame flash fails the test.
    await page.evaluate(async ms => {
      const start = performance.now();
      do {
        await new Promise(resolve => requestAnimationFrame(resolve));
        if (!window.cameraVisible()) throw new Error("Displayed JPEG vanished during a short gap");
        if (document.querySelector("#count").textContent !== "00") throw new Error("Stale hit");
      } while (performance.now()-start<ms);
    }, duration);
  }

  await page.goto(root);
  await waitImage();
  await checkGap(550);
  assert.match(await page.textContent("#signal"),/暂留/);
  assert.equal(await page.textContent("#v2"),"—");
  assert.equal(id,1);
  assert.ok(seen.has("0") && seen.has("1"), "Expected X-Last-Frame to acknowledge the JPEG");
  assert.ok(await page.isDisabled("#save"));

  // A second isolated observation followed by exactly one network failure.
  depth = 595;
  state = "once";
  await page.waitForFunction(() => document.querySelector("#v2").textContent.includes("595"));
  const failure = page.waitForEvent("requestfailed", req => req.url() === root+"frame");
  state = "fail";
  await failure;
  await checkGap(250);
  await page.waitForTimeout(2400);
  assert.equal(await page.evaluate(() => window.cameraVisible()),false,"Old image outlived the stale limit");
  assert.match(await page.textContent("#signal"),/中断/);
  assert.equal(await count(),"00");
  assert.ok(await page.isDisabled("#save"));

  depth = 730;
  state = "stream";
  await waitImage();
  await page.waitForFunction(() => document.querySelector("#count").textContent === "01");
  const pending = page.waitForEvent("download");
  await page.click("#save");
  const download = await pending;
  const data = JSON.parse(await fs.readFile(await download.path(),"utf8"));
  assert.equal(data.input,"live");
  assert.equal(data.virtual_arm,true);
  assert.equal(data.calibration,false);
  assert.equal(data.records.length,1);
  assert.deepEqual(data.records[0].palm,[.65,.42,730]);
  assert.deepEqual(data.records[0].wrist,[.61,.58,735]);
  // When depth is unavailable the live image should continue, without
  // inventing a depth hit or borrowing a measurement from the last round.
  depth = null;
  await page.click("#depth");
  await page.waitForFunction(()=>document.querySelector("#hint").textContent.includes("深度无效"));
  await checkGap(420);
  depth = 690;
  await page.waitForFunction(()=>document.querySelector("#count").textContent==="01");
  for (const mode of ["auto","replay"]) {
    await page.click('[data-mode="'+mode+'"]');
    await waitBlank();
    state = "gap";
    await page.click('[data-mode="live"]');
    await page.waitForTimeout(150);
    assert.equal(await page.evaluate(() => window.cameraVisible()),false, "Image leaked across "+mode);
    assert.equal(await count(),"00");
    state = "stream";
    await waitImage();
  }
  assert.deepEqual(errors,[]);
  console.log("Stage camera gap, recovery, export, depth and mode changes passed");
}

(async () => {
  assert.ok(process.argv[2],"Usage: node tests/stage_browser.cjs <live.html>");
  const html = await fs.readFile(process.argv[2],"utf8");
  const browser = await chromium.launch({executablePath:process.env.BAYHACK_CHROMIUM,
    headless:true, args:["--disable-background-networking"]});
  try { await test(browser,html); }
  finally { await browser.close(); }
})().catch(err => { console.error(err); process.exitCode = 1; });
