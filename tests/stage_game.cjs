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
