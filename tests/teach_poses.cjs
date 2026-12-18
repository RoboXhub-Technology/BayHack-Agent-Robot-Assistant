"use strict";

// Run with node tests/teach_poses.cjs. No additional packages required.
const assert = require("assert").strict;
require("../bayhack/teach_ui/kinematics.js");
require("../bayhack/teach_ui/poses.js");
const { validate, parse, stringify, interpolate, fromStatus } = globalThis.RSPoses;
const { limits } = globalThis.RSKinematics;
const low = limits.map(pair => pair[0]);
const high = limits.map(pair => pair[1]);
const point = { name: "观察位", q: [0, 1, 1.2, 0, 0, 0, 2.1], seconds: 2 };

function test(description, run) {
  run();
  console.log("OK", description);
}

test("offline v1 files round-trip with trimmed names and independent arrays", () => {
  assert.ok(Object.isFrozen(globalThis.RSPoses));
  assert.deepEqual(parse(stringify([])), []);
  const copy = validate([{ ...point, name: "  观察位 " }]);
  assert.deepEqual(copy, [point]);
  copy[0].q[0] = 1;
  assert.equal(point.q[0], 0);
  const points = [point, { name: '{"abc": "💡"}', q: low, seconds: 0.5 }];
  const text = stringify(points);
  assert.deepEqual(JSON.parse(text), {
    format: "bayhack.rs.virtual-teach", version: 1, model: "B601-RS", units: "rad", points
  });
  assert.deepEqual(parse(text), points);
});

test("invalid versions, extra fields, duplicate JSON keys and live sites are rejected", () => {
  const text = stringify([point]);
  const file = JSON.parse(text);
  for (const change of [{ version: 2 }, { units: "deg" }, { model: "B601-DM" }, { format: "site" },
                        { commissioned: true }, { points: undefined }, { points: [{ ...point, skill: "go" }] }]) {
    assert.throws(() => parse(JSON.stringify({ ...file, ...change })));
  }
  assert.throws(() => parse(text.replace('"version":', '"\\u0076ersion": 2, "version":')), /重复/);
  assert.throws(() => parse(text.replace('"name":', '"name": "a", "name":')), /重复/);
  assert.throws(() => parse('{"model":"B601-RS","commissioned":true,"poses":{},"skills":{}}'));
  for (const bad of [file, null, "{", "null", "[]", text + "not JSON"]) assert.throws(() => parse(bad));
});

test("point counts, names and durations have strict boundaries", () => {
  const points = Array.from({ length: 60 }, (_, i) => ({ ...point, name: String(i) }));
  assert.deepEqual(parse(stringify(points)), points);
  assert.throws(() => validate([...points, point]));
  assert.throws(() => validate([point, { ...point, name: " 观察位 " }]), /重复/);
  validate([{ ...point, name: "💡".repeat(24), seconds: 30 }]);
  for (const name of [false, " ", "夹".repeat(25), "a\u0000", "b\n", "\u0085c"]) {
    assert.throws(() => validate([{ ...point, name }]));
  }
  for (const seconds of [0.499, 30.001, "3", true, NaN, Infinity]) {
    assert.throws(() => stringify([{ ...point, seconds }]));
  }
  for (const bad of [undefined, {}, [null], new Array(1)]) assert.throws(() => validate(bad));
});

test("all seven motors must have finite numeric angles inside the published limits", () => {
  for (const q of [low, high]) assert.deepEqual(validate([{ ...point, q }])[0].q, q);
  for (const q of [[], new Array(7), low.slice(1), [...low, 0]]) {
    assert.throws(() => validate([{ ...point, q }]));
  }
  for (const [i, [min, max]] of limits.entries()) {
    for (const value of [min - .00001, max + .00001, NaN, Infinity, "0", true, null]) {
      const q = [...point.q];
      q[i] = value;
      assert.throws(() => validate([{ ...point, q }]));
    }
  }
});

test("playback eases in and out, preserving exact endpoints without overshoot", () => {
  assert.deepEqual(interpolate(low, high, 0), low);
  assert.deepEqual(interpolate(low, high, 1), high);
  assert.deepEqual(interpolate(low, high, .5), low.map((x, i) => (x + high[i]) / 2));
  assert.ok(interpolate(low, high, .1)[6] < .05);
  assert.ok(interpolate(low, high, .9)[6] > 4.95);
  let prev = low;
  for (let i = 1; i <= 100; i++) {
    const q = interpolate(low, high, i / 100);
    assert.ok(q.every((angle, j) => angle >= prev[j] && angle <= high[j]));
    prev = q;
  }
  for (const t of [-1, 1.1, NaN, "1"]) assert.throws(() => interpolate(low, high, t));
  assert.throws(() => interpolate(low, [], 0));
});

test("only healthy RS snapshots with the correct units and motor order can supply virtual angles", () => {
  const status = {
    model: "rs", channel: "can2", units: "rad, rad/s",
    motor_order: ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"],
    positions: point.q, velocities: Array(7).fill(0), codes: Array(7).fill(2),
    enabled: true, active: true, state: "IDLE", mode: "mit", errors: []
  };
  const load = changes => fromStatus(JSON.stringify({ ...status, ...changes }));
  assert.deepEqual(load({}), point.q);
  assert.deepEqual(load({ actions: {} }), point.q);
  assert.throws(() => load({ positions: [...low.slice(0, 6), -.003] }), /夹爪反馈为负/);
  for (const change of [
    { model: "dm" }, { units: "deg" }, { channel: "ttyUSB0" }, { motor_order: [...status.motor_order].reverse() },
    { positions: low.slice(1) }, { positions: [...high.slice(0, 6), 5.01] }, { velocities: [0] },
    { velocities: Array(7).fill("0") }, { codes: Array(7).fill(0) }, { codes: Array(6).fill(2) },
    { enabled: 1 }, { active: false }, { state: "GRAVITY_COMP" }, { mode: "pos_vel" },
    { errors: [1] }, { errors: undefined }
  ]) assert.throws(() => load(change));
  assert.throws(() => fromStatus(stringify([point])));
  assert.throws(() => parse(JSON.stringify(status)));
});
