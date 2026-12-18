// Offline B601-RS geometry only. All transforms map local column vectors into
// base_link, stored row-major, with translation in millimetres.
(function () {
  "use strict";

  // Seeed RS URDF. Preserve the published RPY rounding (including 1.5708).
  // https://github.com/Seeed-Projects/reBot-DevArm/blob/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf
  const limits = Object.freeze([
    [-2.8, 2.8], [0, 3.14], [0, 3.14], [-1.57, 1.57],
    [-1.57, 1.57], [-3.14, 3.14], [0, 5]
  ].map(Object.freeze));

  // All fixed origins in this URDF have yaw = 0. Rotation is Ry(pitch) Rx(roll).
  function origin(x, y, z, roll = 0, pitch = 0) {
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    return [
      cp, sp * sr, sp * cr, x,
      0, cr, -sr, y,
      -sp, cp * sr, cp * cr, z,
      0, 0, 0, 1
    ];
  }

  function rotateZ(angle) {
    const c = Math.cos(angle), s = Math.sin(angle);
    return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  }

  function multiply(a, b) {
    const out = [];
    for (let r = 0; r < 16; r += 4) {
      for (let c = 0; c < 4; c++) {
        out.push(a[r] * b[c] + a[r + 1] * b[4 + c] +
                 a[r + 2] * b[8 + c] + a[r + 3] * b[12 + c]);
      }
    }
    return out;
  }

  // Each revolute joint turns about its own signed Z axis after the origin.
  const joints = [
    [origin(-0.34283, -0.98683, 75), -1],
    [origin(20.343, 27.237, 70, -1.5708), 1],
    [origin(-236, 0, 0), -1],
    [origin(228, -72.746, 4.5), -1],
    [origin(87, -48, -30.75, -1.5708), -1],
    [origin(36.5, 0, 48, 0, 1.5708), -1]
  ];
  const tool = origin(0, 0, 166.21, 3.1416, -1.5708);
  const fingerOrigins = [
    origin(-41.939, -0.073385, 0, 1.5708, -1.5708),
    origin(-41.939, 0.073385, 0, -1.5708, -1.5708)
  ];

  function fk(q) {
    if (!Array.isArray(q) || q.length !== limits.length) {
      throw new TypeError("需要六轴和夹爪电机共七个弧度值");
    }
    const angles = limits.map(([low, high], i) => {
      const value = q[i];
      const name = i === 6 ? "gripper" : "joint" + (i + 1);
      if (!Object.prototype.hasOwnProperty.call(q, i) || !Number.isFinite(value)) {
        throw new TypeError(name + " 必须是有限数值");
      }
      if (value < low || value > high) {
        throw new RangeError(name + " 超出范围 [" + low + ", " + high + "] rad");
      }
      return value;
    });

    const frames = [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]];
    joints.forEach(([offset, sign], i) => {
      frames.push(multiply(multiply(frames[i], offset), rotateZ(sign * angles[i])));
    });
    const end = multiply(frames[6], tool);
    frames.push(end);

    // Seeed's ROS display approximates 0..5 motor rad as 0..50 mm along
    // each finger's local +Z. This does not model bending of the soft tips.
    // https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/ros_publishers.py#L92-L114
    const slide = origin(0, 0, 50 * angles[6] / limits[6][1]);
    const fingers = fingerOrigins.map(offset => multiply(multiply(end, offset), slide));
    return {frames, tcp: [end[3], end[7], end[11]], fingers};
  }

  globalThis.RSKinematics = Object.freeze({fk, limits});
})();
