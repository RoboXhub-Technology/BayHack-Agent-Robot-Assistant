"use strict";

// Run with node tests/teach_kinematics.cjs. No browser, ROS or CAN required.
const assert = require("assert").strict;
require("../bayhack/teach_ui/kinematics.js");
const {fk, limits} = globalThis.RSKinematics;
const zero = Object.freeze(Array(7).fill(0));
const position = m => [m[3], m[7], m[11]];

function near(actual, expected) {
  assert.ok(Array.isArray(actual));
  assert.equal(actual.length, expected.length);
  expected.forEach((value, i) => {
    assert.ok(Math.abs(actual[i] - value) < 1e-8, "index " + i + " got " + actual[i] + ", expected " + value);
  });
}

// Reference transforms independently calculated from Seeed's RS XML with
// T_parent * T_origin * T_axis, preserving the original decimal RPY values.
const home = fk(zero);
assert.equal(home.frames.length, 8);
assert.equal(home.fingers.length, 2);
assert.deepEqual(home.frames[0], [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
[
  [0, 0, 0],
  [-0.34283, -0.98683, 75],
  [20.00017, 26.25017, 145],
  [-215.99983, 26.25017, 145],
  [12.00017, 30.7504372109, 217.7459834701],
  [99.00017, 0.000613525, 265.7460964208],
  [135.50017, 0.0002608973, 217.7460964221],
  [301.7101699989, 0.0002609018, 217.7467069455]
].forEach((xyz, i) => near(position(home.frames[i]), xyz));
near(home.tcp, position(home.frames[7]));
near(position(home.fingers[0]), [259.7711699989, -0.0731240982, 217.7467069455]);
near(position(home.fingers[1]), [259.7711699989, 0.0736459018, 217.7467069455]);

const pose = fk([0.37, 1.52, 1.697, -0.55, 0.42, -0.75, 2.1]);
near(pose.frames[7], [
  0.940212906243, 0.214145297625, 0.264842372817, 471.242065298408,
  0.072684793722, 0.633531145329, -0.770295533325, -94.181048593214,
  -0.332741058026, 0.74349181529, 0.580089052561, 393.297372714147,
  0, 0, 0, 1
]);
near(pose.tcp, position(pose.frames[7]));
near(position(pose.fingers[0]), [427.2977824463, -110.5800162855, 391.5842850123]);
near(position(pose.fingers[1]), [436.3233150518, -83.8787248157, 422.920063548]);

const open = fk([0, 0, 0, 0, 0, 0, 5]);
assert.deepEqual(open.frames, home.frames);
open.fingers.forEach((m, i) => {
  const fixed = home.fingers[i];
  near(position(m), [0, 4, 8].map(row => fixed[row + 3] + 50 * fixed[row + 2]));
});

assert.deepEqual(limits, [
  [-2.8, 2.8], [0, 3.14], [0, 3.14], [-1.57, 1.57],
  [-1.57, 1.57], [-3.14, 3.14], [0, 5]
]);
assert.ok(Object.isFrozen(globalThis.RSKinematics) && Object.isFrozen(limits));
limits.forEach(([low, high], i) => {
  assert.ok(Object.isFrozen(limits[i]));
  for (const value of [low, high, low - 1e-8, high + 1e-8, NaN, Infinity, -Infinity, "0", true, null]) {
    const q = zero.slice();
    q[i] = value;
    if (value === low || value === high) {
      assert.ok(fk(q).tcp.every(Number.isFinite));
    } else {
      assert.throws(() => fk(q), Number.isFinite(value) ? RangeError : TypeError);
    }
  }
});
for (const q of [null, {}, "0000000", Array(7), new Float64Array(7), zero.slice(1), [...zero, 0]]) {
  assert.throws(() => fk(q), TypeError);
}
console.log("B601-RS offline kinematics tests passed");
