// Virtual joint poses only. No driver, file or network access.
(() => {
  "use strict";

  const header = { format: "bayhack.rs.virtual-teach", version: 1, model: "B601-RS", units: "rad" };
  const motors = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"];

  function check(condition, message) {
    if (!condition) throw new Error(message);
  }

  function exactFields(value, fields) {
    if (!value || typeof value !== "object" || Array.isArray(value)) return false;
    const keys = Object.keys(value);
    return keys.length === fields.length && fields.every(field => keys.includes(field));
  }

  function readJson(text) {
    check(typeof text === "string", "需要 JSON 文本");
    let data;
    try {
      data = JSON.parse(text);
    } catch {
      throw new Error("JSON 格式错误");
    }
    // JSON.parse silently overwrites duplicate fields. Inspect keys in the
    // syntactically valid text, including escaped spellings of the same key.
    const objects = [];
    for (const [token] of text.matchAll(/"(?:[^"\\]|\\.)*"\s*:?|[{}]/g)) {
      if (token === "{") objects.push(new Set());
      else if (token === "}") objects.pop();
      else if (token.endsWith(":")) {
        const key = JSON.parse(token.slice(0, -1));
        const keys = objects[objects.length - 1];
        check(!keys.has(key), "JSON 字段重复");
        keys.add(key);
      }
    }
    return data;
  }

  function angles(q) {
    check(Array.isArray(q) && q.length === 7, "需要六轴和夹爪共 7 个弧度值");
    return Array.from(q, (value, i) => {
      const [min, max] = globalThis.RSKinematics.limits[i];
      check(Number.isFinite(value) && value >= min && value <= max,
        motors[i] + " 角度须在 [" + min + ", " + max + "] rad 内");
      return value;
    });
  }

  function validate(points) {
    check(Array.isArray(points) && points.length <= 60, "点位列表最多 60 个点");
    const names = new Set();
    return Array.from(points, point => {
      check(exactFields(point, ["name", "q", "seconds"]), "点位字段不符合格式");
      check(typeof point.name === "string" && !/\p{Cc}/u.test(point.name), "点位名称必须是无控制字符的文本");
      const name = point.name.trim();
      check(name.length > 0 && Array.from(name).length <= 24, "点位名称须为 1 至 24 个字符");
      check(!names.has(name), "点位名称重复");
      names.add(name);
      const seconds = point.seconds;
      check(Number.isFinite(seconds) && seconds >= 0.5 && seconds <= 30, "时长须在 0.5 至 30 秒内");
      return { name, q: angles(point.q), seconds };
    });
  }

  function parse(text) {
    const data = readJson(text);
    check(exactFields(data, [...Object.keys(header), "points"]) &&
      Object.entries(header).every(([key, value]) => data[key] === value),
      "请选择 B601-RS 虚拟示教 v1 弧度文件");
    return validate(data.points);
  }

  function stringify(points) {
    return JSON.stringify({ ...header, points: validate(points) }, null, 2) + "\n";
  }

  function interpolate(q1, q2, t) {
    check(Number.isFinite(t) && t >= 0 && t <= 1, "播放进度须在 0 到 1 之间");
    // Evaluate the quintic from the nearer endpoint for exact start/end values.
    const start = angles(t <= 0.5 ? q1 : q2);
    const end = angles(t <= 0.5 ? q2 : q1);
    const u = Math.min(t, 1 - t);
    const blend = u ** 3 * (10 + u * (6 * u - 15));
    return start.map((value, i) => value + blend * (end[i] - value));
  }

  function fromStatus(text) {
    const data = readJson(text);
    check(data && data.model === "rs" && data.units === "rad, rad/s" &&
      typeof data.channel === "string" && /^can[0-9]+$/.test(data.channel),
      "需要 B601-RS 的 bayhack.rs status 快照");
    check(Array.isArray(data.motor_order) && data.motor_order.length === 7 &&
      motors.every((motor, i) => motor === data.motor_order[i]), "快照的电机顺序不符");
    check(data.enabled === true && data.active === true && data.state === "IDLE" && data.mode === "mit" &&
      Array.isArray(data.errors) && data.errors.length === 0, "快照须为已使能、无故障的 MIT 空闲状态");
    check(Array.isArray(data.codes) && data.codes.length === 7 && data.codes.every(code => code === 2),
      "快照的七路状态码须全部为 2");
    check(Array.isArray(data.velocities) && data.velocities.length === 7 && data.velocities.every(Number.isFinite),
      "快照的七路速度反馈无效");
    check(!(Array.isArray(data.positions) && data.positions[6] < 0),
      "夹爪反馈为负，无法映射到虚拟夹爪的 [0, 5] rad 范围");
    return angles(data.positions);
  }

  globalThis.RSPoses = Object.freeze({ validate, parse, stringify, interpolate, fromStatus });
})();
