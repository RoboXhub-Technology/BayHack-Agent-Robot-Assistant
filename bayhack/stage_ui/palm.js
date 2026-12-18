// Read-only hand landmarks and target. Coordinates use the displayed image, not CSS offsets.
(() => {
  "use strict";
  const TAU = Math.PI * 2;
  const backgrounds = new WeakMap();
  const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

  function glow(c, x, y, radius, color) {
    const fill = c.createRadialGradient(x, y, 0, x, y, radius);
    fill.addColorStop(0, color);
    fill.addColorStop(1, "transparent");
    c.fillStyle = fill;
    c.fillRect(x - radius, y - radius, radius * 2, radius * 2);
  }

  function arc(c, x, y, r, color, width = 0, start = 0, end = TAU) {
    c.beginPath();
    c.arc(x, y, r, start, end);
    if (width) {
      c.strokeStyle = color;
      c.lineWidth = width;
      c.stroke();
    } else {
      c.fillStyle = color;
      c.fill();
    }
  }

  // Keep the grid out of the animation loop, especially on the Jetson display.
  function grid(canvas, w, h, u) {
    let layer = backgrounds.get(canvas);
    if (layer && layer.width === w && layer.height === h) return layer;
    layer = document.createElement("canvas");
    layer.width = w;
    layer.height = h;
    const c = layer.getContext("2d");
    c.fillStyle = "#041423";
    c.fillRect(0, 0, w, h);
    glow(c, .18*w, .39*h, .83*w, "#006c7166");
    glow(c, .83*w, .74*h, .64*w, "#17588155");
    const step = Math.max(4, Math.round(12*u));
    const dot = Math.max(1, u);
    for (let x = w/2 % (step*6); x <= w; x += step*6) {
      c.fillStyle = "#8cdcea10";
      c.fillRect(x, 0, dot, h);
    }
    for (let y = h/2 % (step*6); y <= h; y += step*6) {
      c.fillStyle = "#8cdcea10";
      c.fillRect(0, y, w, dot);
    }
    for (let x = w/2 % step; x <= w; x += step) {
      for (let y = h/2 % step; y <= h; y += step) {
        c.fillStyle = "#82d8e932";
        c.fillRect(x, y, dot*1.35, dot*1.35);
        if ((x-w/2) % (step*6) || (y-h/2) % (step*6)) continue;
        c.fillStyle = "#82d8e953";
        c.fillRect(x-3*u, y, 6*u, dot);
        c.fillRect(x, y-3*u, dot, 6*u);
      }
    }
    backgrounds.set(canvas, layer);
    return layer;
  }

  // The virtual hand faces the camera, with its thumb on the left. Anchor the
  // outline to the same knuckles as the skeleton so it follows the actual pose.
  function scanHand(c, points, t, u) {
    const s = distance(points[0], points[12]) / .422;
    if (s < 1) return;
    const at = (i, dx, dy) => [points[i][0] + dx*s, points[i][1] + dy*s];
    const skin = new Path2D();
    const cubic = (a, b, d) => skin.bezierCurveTo(...a, ...b, ...d);
    skin.moveTo(...at(0, -.067, .108));
    cubic(at(0, -.048, -.008), at(1, -.014, .042), at(1, -.032, .007));
    cubic(at(2, -.012, .032), at(3, -.014, .026), at(3, -.025, .009));
    skin.quadraticCurveTo(...at(3, -.033, -.003), ...at(4, -.018, .013));
    cubic(at(4, -.031, -.019), at(4, .001, -.028), at(4, .019, -.004));
    cubic(at(4, .032, .012), at(3, .019, -.023), at(3, .025, -.009));
    cubic(at(3, .047, .013), at(5, -.016, .076), at(5, -.026, .006));

    for (const [i, width] of [[5, .023], [9, .024], [13, .022], [17, .018]]) {
      // Rounded pads narrow at the last phalanx. A curved web joins adjacent fingers.
      const tip = i+3, r = width*.84;
      skin.quadraticCurveTo(...at(i, -width, -.032), ...at(i+1, -width, .004));
      cubic(at(i+1, -width, -.012), at(i+2, -width, .008), at(tip, -r, .007));
      cubic(at(tip, -r, .007-1.42*r), at(tip, r, .007-1.42*r), at(tip, r, .007));
      cubic(at(i+2, width, .008), at(i+1, width, -.012), at(i+1, width, .004));
      if (i !== 17) {
        const [x, y] = points[i], [nx, ny] = points[i+4];
        cubic(at(i, width, -.05), at(i, width, -.023), [(x+nx)/2, (y+ny)/2-.022*s]);
      }
    }
    cubic(at(17, .025, -.021), at(17, .028, .009), at(17, .023, .06));
    cubic(at(17, .013, .146), at(0, .052, -.046), at(0, .066, .108));
    skin.closePath();

    const [x, y] = points[0];
    glow(c, x, y-.18*s, .36*s, "#00cec43b");
    const tint = c.createLinearGradient(x, y-.45*s, x, y+.108*s);
    tint.addColorStop(0, "#43ebd99f");
    tint.addColorStop(.4, "#0ea7be88");
    tint.addColorStop(.78, "#087ca780");
    tint.addColorStop(1, "#087ca700");
    c.fillStyle = tint;
    c.fill(skin);
    c.save();
    c.clip(skin);
    glow(c, x-.06*s, y-.11*s, .13*s, "#52f2d643");
    glow(c, x+.08*s, y-.14*s, .11*s, "#00c6ed48");
    const scan = y-.46*s + ((t*.36) % 1)*.52*s;
    const band = c.createLinearGradient(0, scan-.07*s, 0, scan);
    band.addColorStop(0, "transparent");
    band.addColorStop(1, "#78ffef2c");
    c.fillStyle = band;
    c.fillRect(x-.28*s, scan-.07*s, .55*s, .07*s);
    c.fillStyle = "#a2fff73e";
    c.fillRect(x-.28*s, scan, .55*s, u);
    c.fillStyle = "#a1fefa17";
    for (let i=0; i<180; ++i) c.fillRect(x-.28*s, y-.47*s + i*.003*s, .55*s, .54*u);
    c.restore();
    const rim = c.createLinearGradient(x, y, x, y+.108*s);
    rim.addColorStop(0, "#7efff2bd");
    rim.addColorStop(1, "#7efff200");
    c.lineWidth = 1.4*u;
    c.strokeStyle = rim;
    c.stroke(skin);
  }

  function skeleton(c, pts, u) {
    c.beginPath();
    for (const chain of [[0,5,9,13,17,0], [0,1,2,3,4], [5,6,7,8], [9,10,11,12],
                         [13,14,15,16], [17,18,19,20]]) {
      c.moveTo(...pts[chain[0]]);
      for (const i of chain.slice(1)) c.lineTo(...pts[i]);
    }
    c.strokeStyle = "#002533a1";
    c.lineWidth = 4.4*u;
    c.stroke();
    c.strokeStyle = "#73ffdf";
    c.lineWidth = 2*u;
    c.stroke();
    pts.forEach(([x,y], i) => {
      const tip = i > 0 && i % 4 === 0;
      const r = (tip ? 4.6 : 3.3)*u;
      if (tip) glow(c, x, y, r*4, "#51ffdfaa");
      arc(c, x, y, r+1.5*u, "#043847");
      arc(c, x, y, r, tip ? "#edfffa" : "#62feda");
    });
  }

  function palmMark(c, [x,y], u) {
    glow(c, x, y, 32*u, "#62ffdf91");
    arc(c, x, y, 13*u, "#014155d9");
    arc(c, x, y, 12*u, "#5efbe5", 2*u);
    arc(c, x, y, 5*u, "#ffffff");
    for (let i=0; i<4; i++) {
      const phase = i*Math.PI/2;
      arc(c, x, y, 17*u, "#e1fffa", 2*u, phase-.32, phase+.32);
    }
  }

  function wristMark(c, [x,y], u) {
    c.save();
    c.translate(x, y);
    c.rotate(Math.PI/4);
    c.fillStyle = "#1f2c56";
    c.fillRect(-7*u, -7*u, 14*u, 14*u);
    c.lineWidth = 2*u;
    c.strokeStyle = "#c9caff";
    c.strokeRect(-7*u, -7*u, 14*u, 14*u);
    arc(c, 0, 0, 3.5*u, "#ececff");
    c.restore();
  }

  function aim(c, [x,y], r, u, t, progress, hit, done) {
    const active = hit || done;
    const ink = active ? "#3dffb2" : "#ffad36";
    const light = active ? "#dffff1" : "#ffdf85";
    const phase = -Math.PI/2;
    const pulse = (t*.68) % 1;
    glow(c, x, y, r*1.8, ink+"3d");
    arc(c, x, y, r, ink+"14");
    arc(c, x, y, r, "#281f21a6", 6*u);
    arc(c, x, y, r, ink, 3.3*u);
    arc(c, x, y, r*.73, light+"7d", u);
    c.save();
    c.globalAlpha = .54*(1-pulse);
    arc(c, x, y, r*(1.12+.48*pulse), ink, 1.7*u);
    c.restore();
    const halo = r+8*u;
    arc(c, x, y, halo, "#03151d80", 4*u);
    if (progress > 0 || done) {
      arc(c, x, y, halo, light, 4.2*u, phase, phase+TAU*(done ? 1 : progress));
    }
    for (let i=0; i<4; ++i) {
      const a=i*TAU/4;
      arc(c, x, y, halo+6*u, ink, 2.4*u, a+t*.36-.26, a+t*.36+.26);
      c.beginPath();
      c.moveTo(x+(r-6*u)*Math.cos(a), y+(r-6*u)*Math.sin(a));
      c.lineTo(x+(r+3*u)*Math.cos(a), y+(r+3*u)*Math.sin(a));
      c.strokeStyle=light;
      c.stroke();
    }
    arc(c, x, y, 6*u, "#261e17cb");
    arc(c, x, y, 4*u, light);
  }

  window.paintPalm = function(canvas, data) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.round(rect.width*dpr), h = Math.round(rect.height*dpr);
    if (!w || !h) return;
    if (canvas.width !== w) canvas.width = w;
    if (canvas.height !== h) canvas.height = h;
    const c = canvas.getContext("2d");
    const short = Math.min(w,h), u = short/540;
    const pixel = p => [p[0]*w,p[1]*h];
    const t = data.time || 0;
    const palm = data.palm && pixel(data.palm);
    const target = data.target && pixel(data.target);
    const radius = data.radius*short;
    c.save();
    c.lineCap = c.lineJoin = "round";
    if (data.virtual) c.drawImage(grid(canvas,w,h,u),0,0);
    else if (data.image?.naturalWidth) {
      c.drawImage(data.image,0,0,w,h);
      if (data.opacity<1) {
        c.fillStyle = "rgba(4,20,35,"+(1-data.opacity)+")";
        c.fillRect(0,0,w,h);
      }
    }
    else {
      c.fillStyle = "#041423";
      c.fillRect(0,0,w,h);
    }
    const trail = data.trail || [];
    for (let i=1; i<trail.length; ++i) {
      const a = i/trail.length;
      c.beginPath();
      c.moveTo(...pixel(trail[i-1]));
      c.lineTo(...pixel(trail[i]));
      c.lineWidth = (1+3*a)*u;
      c.strokeStyle = "rgba(70, 235, 206, "+(.52*a)+")";
      c.stroke();
    }
    if (palm && target && distance(palm,target)>radius+24*u && !data.completed) {
      const guide = c.createLinearGradient(...palm,...target);
      guide.addColorStop(0, "#76ffe500");
      guide.addColorStop(.5, "#a3f6e5ad");
      guide.addColorStop(1, "#ffe8a000");
      c.strokeStyle = guide;
      c.setLineDash([3*u,7*u]);
      c.lineDashOffset = -t*14*u;
      c.lineWidth = 1.7*u;
      c.beginPath(); c.moveTo(...palm); c.lineTo(...target); c.stroke();
      c.setLineDash([]);
    }
    if (data.points?.length === 21) {
      const pts = data.points.map(pixel);
      if (data.virtual) scanHand(c,pts,t,u);
      skeleton(c,pts,u);
    }
    if (target && radius > 0) {
      aim(c,target,radius,u,t,Math.min(1,Math.max(0,data.progress)),data.hit,data.completed);
    }
    if (data.wrist) wristMark(c,pixel(data.wrist),u);
    if (palm) palmMark(c,palm,u);
    c.restore();
  };
})();
