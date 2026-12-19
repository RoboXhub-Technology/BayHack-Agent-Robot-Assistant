"use strict";
const assert = require("node:assert/strict");
global.window = global;
require("../bayhack/stage_ui/game.js");
const {Round} = StageGame;
const game = new Round(24);
let time = 0;
for (let index=0; index<24; index++) {
  const p = game.target;
  assert.ok(p[0]>=.24 && p[0]<=.76 && p[1]>=.32 && p[1]<=.71);
  if (index) {
    const [x,y] = game.goals[index-1];
    assert.ok(Math.hypot(p[0]-x,p[1]-y)>.23);
  }
  assert.equal(game.observe(time+=20, p,null,16/9),false);
  assert.equal(game.observe(time+=180,p,null,16/9),false);
  assert.equal(game.observe(time+=90,p,null,16/9),true);
  assert.equal(game.samples.length,index+1);
}
assert.ok(game.completed);
assert.equal(game.observe(time+100,game.target,null,16/9),false);

const depth = new Round(2,true);
const hit = (t,z,x=.65)=>depth.observe(t,[x,.42,z],[.65,.55,z],16/9);
hit(0,null);
assert.equal(depth.reference,null);
hit(20,500);
assert.equal(depth.reference,500);
hit(220,540);
assert.ok(depth.progress>0);
hit(220,540);
hit(200,510);
assert.equal(depth.samples.length,0);
hit(280,541);
assert.equal(depth.progress,0);
hit(300,460);
hit(650,460);
assert.equal(depth.progress,0);
hit(750,500,.71);
assert.equal(depth.hit,false);
hit(770,500);
depth.observe(960,null,null,16/9);
hit(990,500);
assert.equal(depth.progress,0);
hit(1110,460);
assert.equal(hit(1250,540),true);
assert.equal(depth.samples.length,1);

// Video can run faster than hand detection. Never assign new dwell time to
// a repeated result or feed visually stabilized coordinates back into scoring.
require("../bayhack/stage_ui/live.js");
const preview = new StagePreview();
let sequence = 0;
const frame = (ms, hand_ms, x=.65, queued=0) => {
  const image = {frame:++sequence};
  preview.push({id:sequence,ms,hand_ms,delay:5,palm:[x,.42,510],wrist:[x,.61,530]},image,
    ms+queued+5,ms+queued+8,ms+queued);
  return preview.read(ms+queued+10);
};
assert.equal(preview.read(0).state,"starting");
const first = frame(1000,1000);
assert.equal(first.raw.hand_ms,1000);
assert.equal(preview.read(1020).raw,null);
const repeated = frame(1030,1000);
assert.equal(repeated.raw,null);
assert.notEqual(repeated.image,first.image);
const shifted = frame(1060,1030,.66);
assert.equal(shifted.raw.hand_ms,1030);
assert.equal(shifted.raw.palm[0],.66);
assert.ok(shifted.overlay.palm[0]>.65 && shifted.overlay.palm[0]<.66);
assert.equal(frame(1090,1040,.68,220).raw,null); // detector age includes time on server
assert.equal(frame(1330,null).raw,null);
const visible = frame(1360,1350);
assert.equal(visible.raw.hand_ms,1350);
preview.error();
assert.equal(preview.read(1380).image,visible.image);
assert.equal(preview.read(1400).state,"hold");
assert.equal(preview.read(1410).raw,undefined);
assert.equal(frame(1420,1350).raw,null);
const recovered = frame(1450,1450);
const held = preview.read(2080);
assert.equal(held.state,"hold");
assert.equal(held.image,recovered.image);
assert.equal(held.overlay,undefined);
assert.equal(preview.read(3500).state,"lost");
assert.equal(preview.read(3501).image,undefined);
assert.equal(frame(3510,3510).state,"live");
preview.reset();
assert.equal(preview.read(3520).image,undefined);
assert.equal(frame(3530,3510).raw,null);

// Only completed, timestamped desk measurements go into the shareable card.
require("../bayhack/stage_ui/desk.js");
const result = {
  count:3, raised_mm:31.2, lateral_mm:2.1, baseline_mm:19, wrist_mm:50.2,
  target_mm:30, tolerance_mm:10, duration_ms:7120, palm_errors_mm:[null,-2,5],
  lift_trace:[[0,0],[100,-2],[350,16],[601,30],[701,31.2]],
  file:"private", camera:"private", serial:"private", jpg:"private"
};
const card=deskResultSvg(result);
assert.match(card,/^<svg .*<\/svg>$/);
for (const value of ["31.2 mm","30 ± 10 mm","3 个","7.1 s","0.7 s","缺少连续样本"])
  assert.ok(card.includes(value));
assert.doesNotMatch(card,/private|href|<image|<script|data:|NaN|Infinity/);
const trace = /<path d="(M[^"]+)" stroke="#006f5c"/.exec(card)[1];
assert.equal(trace.replace(/[^ML]/g,""),"MLLML");
assert.equal(deskResultSvg(null),null);
assert.equal(deskResultSvg({...result,raised_mm:"<script>"}),null);
assert.equal(deskResultSvg({...result,lift_trace:[[0,0],[0,31.2]]}),null);
assert.equal(deskResultSvg({...result,lift_trace:[[0,0],[150,22.2]]}),null);
assert.doesNotMatch(deskResultSvg({...result,lift_trace:[[0,0],[150,31.2]]}),/缺少连续样本/);
