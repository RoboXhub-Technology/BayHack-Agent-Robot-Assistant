"use strict";
// Optional integration test. First run python -m bayhack.teach --no-open.
// Needs Playwright and Chromium only on the developer's workstation.
const { chromium } = require("playwright");
const assert = require("node:assert/strict");
const fs = require("node:fs/promises");
const path = require("node:path");
const { pathToFileURL } = require("node:url");

async function test(browser) {
  const page = await browser.newPage({ viewport: { width: 1280, height: 720 } });
  page.setDefaultTimeout(5000);
  const errors = [], external = [];
  page.on("pageerror", e => errors.push(e.message));
  page.on("console", m => { if (m.type() === "error") errors.push(m.text()); });
  page.on("request", r => { if (!r.url().startsWith("file:")) external.push(r.url()); });
  page.on("websocket", ws => external.push(ws.url()));
  await page.context().setOffline(true);
  await page.goto(pathToFileURL(path.resolve(__dirname, "../runs/b601-teach.html")).href);
  const at = sel => page.locator(sel);
  const click = sel => at(sel).click();
  const labels = () => at(".meta strong").allTextContents();
  async function enter(sel, value) {
    await at(sel).fill(String(value));
    await at(sel).press("Enter");
  }
  async function upload(label, content) {
    await click("#import");
    const chosen = page.waitForEvent("filechooser");
    await at("#menu").getByText(label).click();
    await (await chosen).setFiles({
      name: "test.json", mimeType: "application/json", buffer: Buffer.from(content)
    });
  }
  const canvas = at("#arm");
  await page.waitForFunction(() => document.getElementById("arm").width > 800);
  const ink = () => canvas.evaluate(c => {
    const data = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
    let n = 0;
    for (let i=0; i<data.length; i+=4) if (data[i]<95 && data[i+3]===255) n++;
    return n;
  });
  assert.ok(await ink() > 10000);
  assert.deepEqual(await labels(), ["初始姿态","左侧观察","右侧观察"]);
  for (const view of ["top", "side", "front", "iso"]) {
    await click('[data-view="'+view+'"]');
    assert.ok(await ink()>5000);
  }
  await click("#zoomIn");
  await click("#zoomOut");
  const rect = await canvas.boundingBox();
  await page.mouse.move(rect.x+260, rect.y+150);
  await page.mouse.down();
  await page.mouse.move(rect.x+320, rect.y+100);
  await page.mouse.up();
  assert.equal(await at('.views [aria-pressed="true"]').count(), 0);
  await canvas.dblclick();
  assert.equal(await at('[data-view="iso"]').getAttribute("aria-pressed"), "true");
  await click("#trace");
  await click('[aria-label="增大基座旋转"]');
  assert.equal(await at("#value0").inputValue(), "1");
  await click('[data-unit="rad"]');
  assert.equal(await at("#value0").inputValue(), "0.0175");
  await enter("#value2", "0");
  await at("#warning").waitFor();
  assert.match(await at("#warning").innerText(),/低于基座平面/);
  await enter("#value2", "1.01");
  await at("#warning").waitFor({state:"hidden"});
  await enter("#value0", "-2.81");
  assert.equal(await at("#value0").inputValue(), "0.0175");
  await enter("#value0", "-2.8");
  assert.ok(await at('[aria-label="减小基座旋转"]').isDisabled());
  await enter("#value0", ".4");
  await at('input[type="range"]').first().press("ArrowRight");
  assert.equal(await at("#value0").inputValue(), "0.45");
  await click("#add");
  const name = at("#content input").first(), seconds = at("#content input").last();
  await name.fill("初始姿态");
  await click("#ok");
  assert.match(await at("#error").innerText(), /重复/);
  await name.fill("新姿态");
  await seconds.fill("0.3");
  await click("#ok");
  assert.match(await at("#error").innerText(), /时长/);
  await seconds.fill("0.5");
  await click("#ok");
  assert.equal((await labels()).length, 4);
  await enter("#value6", "3");
  await click("#update");
  await click("#ok");
  await at(".point .icon").last().click();
  await at("#menu").getByText("向前移动").click();
  await click(".point.active .icon");
  await at("#menu").getByText("名称与时长").click();
  await name.fill("<i>Pose</i>");
  await click("#ok");
  assert.equal((await labels())[2], "<i>Pose</i>");
  assert.equal(await at(".meta strong i").count(), 0);
  const exported = page.waitForEvent("download");
  await click("#export");
  const file = await exported;
  assert.equal(file.suggestedFilename(), "b601-virtual-teach.json");
  const text = await fs.readFile(await file.path(), "utf8");
  const saved = JSON.parse(text);
  assert.equal(saved.format, "bayhack.rs.virtual-teach");
  assert.equal(saved.points[2].q[6], 3);
  assert.equal(saved.points[2].q[0], .45);
  await click(".point.active .icon");
  await at("#menu").getByText("删除点位").click();
  await click("#ok");
  assert.equal((await labels()).length, 3);
  await upload("导入点位文件", '{"channel":"can2","commissioned":true}');
  await at("#notice").filter({hasText:"导入失败"}).waitFor();
  assert.equal((await labels()).length, 3);
  await upload("导入点位文件", text);
  await click("#ok");
  assert.deepEqual(await labels(), saved.points.map(p=>p.name));
  const status = {
    model:"rs",channel:"can2",units:"rad, rad/s",enabled:true,active:true,mode:"mit",state:"IDLE",
    motor_order:["joint1","joint2","joint3","joint4","joint5","joint6","gripper"],
    codes:Array(7).fill(2),positions:[.18,.5,1.2,0,0,0,2.4],velocities:Array(7).fill(0),errors:[]
  };
  await upload("读取姿态快照",JSON.stringify(status));
  await click("#ok");
  assert.equal(await at("#value0").inputValue(), "0.18");
  assert.equal((await labels()).length, 4);
  await click("#export");
  assert.match(await at("#modalTitle").innerText(), /仅导出/);
  await click("#cancel");
  await click("#loop");
  await click("#play");
  await click("#ok");
  await page.waitForFunction(()=>parseFloat(document.getElementById("time").textContent)>0.1);
  assert.ok(await at("#value0").isDisabled());
  assert.ok(await at("#add").isDisabled());
  await click("#play");
  const frozen = await at("#time").innerText();
  await page.waitForTimeout(200);
  assert.equal(await at("#time").innerText(),frozen);
  await click("#play");
  await click("#stop");
  assert.ok(await at("#value0").isEnabled());
  await click("#loop");
  const short = saved.points.slice(0,2).map(p=>({...p,seconds:.5}));
  await upload("导入点位文件", JSON.stringify({...saved,points:short}));
  await click("#ok");
  await click("#play");
  await at("#stop").waitFor({state:"hidden"});
  assert.equal(await at(".point.active strong").innerText(),short[1].name);
  await click("#listMenu");
  await at("#menu").getByText("清空序列").click();
  await click("#ok");
  assert.ok(await at("#play").isDisabled());
  assert.ok(await at("#export").isDisabled());
  await click(".add-point");
  await click("#ok");
  assert.equal((await labels()).length,1);
  const many = Array.from({length:60},(_,i)=>({...short[0],name:"P"+i}));
  await upload("导入点位文件",JSON.stringify({...saved,points:many}));
  await click("#ok");
  assert.equal((await labels()).length,60);
  assert.ok(await at("#add").isDisabled());
  await at(".point .select").last().click();
  assert.equal(await at(".point.active strong").innerText(),"P59");
  for (const [width,height] of [[1440,900],[1024,768],[390,844]]) {
    await page.setViewportSize({width,height});
    assert.equal(await page.evaluate(()=>document.body.scrollWidth),width);
  }
  assert.deepEqual(external,[]);
  assert.deepEqual(errors,[]);
  console.log("B601-RS offline Chromium integration passed");
}

(async()=>{
  const browser = await chromium.launch({executablePath:process.env.BAYHACK_CHROMIUM,headless:true,
    args:["--disable-background-networking"]});
  try { await test(browser); }
  finally { await browser.close(); }
})().catch(err=>{ console.error(err); process.exitCode=1; });
