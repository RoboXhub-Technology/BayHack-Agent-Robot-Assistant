// Orthographic CAD preview. A small depth buffer keeps the same model usable
// on Jetson Chromium without requiring a working WebGL/ANGLE configuration.
(() => {
  "use strict";
  const PI = Math.PI;
  const finishes = {
    base_black: [43, 50, 55], motor_black: [42, 47, 51], pla_black: [54, 60, 62],
    wordmark_black: [14, 17, 18], anodized_silver: [196, 203, 206], seeed_green: [180, 214, 39]
  };
  // Keep the bounds of each separate mesh in its link's coordinate frame.
  function localBox(xyz) {
    const min=[Infinity,Infinity,Infinity], max=[-Infinity,-Infinity,-Infinity];
    for (let i=0; i<xyz.length; i++) {
      const axis=i%3;
      min[axis]=Math.min(min[axis],xyz[i]); max[axis]=Math.max(max[axis],xyz[i]);
    }
    return {center:min.map((x,i)=>(x+max[i])/2), half:min.map((x,i)=>(max[i]-x)/2)};
  }
  const parts = RSMesh.map(([link, name, count, data]) => {
    const bytes = Uint8Array.from(atob(data), c => c.charCodeAt(0));
    const xyz = Float32Array.from(new Int16Array(bytes.buffer, 0, count * 3), x => x * .01);
    return {link, xyz, box:localBox(xyz), pixels: new Float32Array(xyz.length),
      faces: new Uint16Array(bytes.buffer, count * 6), color: finishes[name]};
  });

  // Project the center and three half-axes of each box. This encloses all
  // eight corners without transforming every mesh vertex at every waypoint.
  function sweepBounds(sweep, ca, sa, ce, se) {
    let minX=Infinity, maxX=-Infinity, minY=Infinity, maxY=-Infinity;
    for (const pose of sweep) {
      const [x,y,z]=pose.tcp;
      const tx=ca*x+sa*y, ty=se*(sa*x-ca*y)-ce*z;
      minX=Math.min(minX,tx); maxX=Math.max(maxX,tx);
      minY=Math.min(minY,ty); maxY=Math.max(maxY,ty);
      for (const {link,box} of parts) {
        const m=link<8 ? pose.frames[link] : pose.fingers[link-8];
        let u=ca*m[3]+sa*m[7], v=se*(sa*m[3]-ca*m[7])-ce*m[11];
        let du=0, dv=0;
        for (let i=0; i<3; i++) {
          const a=ca*m[i]+sa*m[4+i], b=se*(sa*m[i]-ca*m[4+i])-ce*m[8+i];
          u+=a*box.center[i]; v+=b*box.center[i];
          du+=Math.abs(a)*box.half[i]; dv+=Math.abs(b)*box.half[i];
        }
        minX=Math.min(minX,u-du); maxX=Math.max(maxX,u+du);
        minY=Math.min(minY,v-dv); maxY=Math.max(maxY,v+dv);
      }
    }
    return {minX,maxX,minY,maxY};
  }

  // Inputs are in screen pixels, with depth increasing towards the eye.
  function raster(part, depth, image, highlight) {
    const {faces, pixels: v, color} = part;
    const {width: w, height: h, data} = image;
    const tint = highlight ? .29 : 0;
    for (let t = 0; t < faces.length; t += 3) {
      const a = faces[t] * 3, b = faces[t+1] * 3, c = faces[t+2] * 3;
      const x = v[a], y = v[a+1], z = v[a+2];
      const bx = v[b]-x, by = v[b+1]-y, bz = v[b+2]-z;
      const cx = v[c]-x, cy = v[c+1]-y, cz = v[c+2]-z;
      const det = bx*cy - cx*by;
      if (det >= -.001) continue;
      const x0 = Math.max(0, Math.ceil(x+Math.min(0,bx,cx)));
      const x1 = Math.min(w-1, Math.floor(x+Math.max(0,bx,cx)));
      const y0 = Math.max(0, Math.ceil(y+Math.min(0,by,cy)));
      const y1 = Math.min(h-1, Math.floor(y+Math.max(0,by,cy)));
      if (x1 < x0 || y1 < y0) continue;
      let nx = bz*cy-by*cz, ny = bx*cz-bz*cx, nz = -det;
      const inv = 1 / Math.sqrt(nx*nx + ny*ny + nz*nz);
      nx *= inv; ny *= inv; nz *= inv;
      const key = Math.max(0, -.38*nx - .77*ny + .51*nz);
      const rim = Math.max(0, .84*nx - .46*ny - .28*nz);
      const gloss = Math.max(0, -.22*nx - .45*ny + .86*nz);
      const light = .51 - .17*ny + .64*key + .38*rim;
      const spec = 46*Math.pow(gloss, 16) + 32*rim*rim + 15*(1-nz);
      const r = (color[0]*light + spec)*(1-tint) + 7*tint;
      const g = (color[1]*light + spec)*(1-tint) + 183*tint;
      const blue = (color[2]*light + spec + 3)*(1-tint) + 170*tint;
      for (let j = y0; j <= y1; j++) {
        let u = (x0-x)*cy - (j-y)*cx, v2 = (j-y)*bx - (x0-x)*by;
        for (let i = x0, p = j*w+x0; i <= x1; i++, p++, u+=cy, v2-=by) {
          if (u > .0001 || v2 > .0001 || u + v2 < det-.0001) continue;
          const d = z + (u*bz + v2*cz)/det;
          if (d <= depth[p]) continue;
          depth[p] = d;
          const k = p*4;
          data[k]=r; data[k+1]=g; data[k+2]=blue; data[k+3]=255;
        }
      }
    }
  }

  const buffer = document.createElement("canvas");
  const ctx = buffer.getContext("2d");
  let image, depth;
  function paint(canvas, pose, view, {path=[], sweep=null, active=-1, mini=false, moving=false, playing=false}={}) {
    const size = canvas.getBoundingClientRect();
    const w = Math.round(size.width), h = Math.round(size.height);
    if (!w || !h) return;
    const scale = mini ? 2 : Math.max(1, Math.min(moving ? 1 : 2, 1850/w, 1450/h));
    const W = Math.round(w*scale), H = Math.round(h*scale);
    if (canvas.width !== W || canvas.height !== H) { canvas.width=W; canvas.height=H; }
    if (!image || image.width !== W || image.height !== H) {
      buffer.width=W; buffer.height=H;
      image=ctx.createImageData(W,H); depth=new Float32Array(W*H);
    }
    const g = canvas.getContext("2d");
    g.setTransform(scale,0,0,scale,0,0);
    g.clearRect(0,0,w,h);
    const ca = Math.cos(view.yaw), sa = Math.sin(view.yaw);
    const ce = Math.cos(view.pitch), se = Math.sin(view.pitch);
    const frames = pose.frames.concat(pose.fingers);
    let minX=Infinity, maxX=-Infinity, minY=Infinity, maxY=-Infinity, low=Infinity;
    for (const {link, xyz, pixels} of parts) {
      const m = frames[link];
      for (let i=0; i<xyz.length; i+=3) {
        const a=xyz[i], b=xyz[i+1], c=xyz[i+2];
        const x=m[0]*a+m[1]*b+m[2]*c+m[3], y=m[4]*a+m[5]*b+m[6]*c+m[7];
        const z=m[8]*a+m[9]*b+m[10]*c+m[11], lat=sa*x-ca*y;
        const u=ca*x+sa*y, v=se*lat-ce*z;
        pixels[i]=u; pixels[i+1]=v; pixels[i+2]=ce*lat+se*z;
        if (link) low=Math.min(low,z);
        minX=Math.min(minX,u); maxX=Math.max(maxX,u); minY=Math.min(minY,v); maxY=Math.max(maxY,v);
      }
    }
    const margin = mini ? 5 : Math.min(42,w*.09);
    const top = mini ? 4 : Math.min(h*.14,66);
    const bottom = mini ? 4 : Math.min(h*.145,68);
    // Bounds are in projected millimetres. Resizing or zooming needs no
    // traversal of the trajectory. Orbiting invalidates them explicitly.
    const track = sweep && sweep.length ? sweep : null;
    if (!view.bounds || view.track !== track) {
      view.track=track;
      view.bounds=track ? sweepBounds(track,ca,sa,ce,se) : {minX,maxX,minY,maxY};
    }
    const bounds=view.bounds;
    // On small displays leave room for the tool stack beside the gripper.
    const inset=!mini && w<680 ? 34 : 0;
    const spanX=w-2*margin-inset, spanY=h-top-bottom;
    const fit=()=>Math.min(spanX/(bounds.maxX-bounds.minX), spanY/(bounds.maxY-bounds.minY));
    if (!track || !playing) {
      // Manual adjustment can grow the visible area, never shrink it back
      // on each frame. Keep the camera still while there is space to spare.
      const current=fit();
      const cx=(bounds.maxX+bounds.minX)/2, cy=(bounds.maxY+bounds.minY)/2;
      const dx=spanX/(2*current), dy=spanY/(2*current);
      if (minX<cx-dx-.001 || maxX>cx+dx+.001 || minY<cy-dy-.001 || maxY>cy+dy+.001) {
        bounds.minX=Math.min(cx-dx,minX); bounds.maxX=Math.max(cx+dx,maxX);
        bounds.minY=Math.min(cy-dy,minY); bounds.maxY=Math.max(cy+dy,maxY);
      }
    }
    const k = fit() * view.zoom;
    const ox=(w-inset)/2-(bounds.maxX+bounds.minX)*k/2 + view.panX;
    const oy=(h+top-bottom)/2-(bounds.maxY+bounds.minY)*k/2 + view.panY;
    function project([x,y,z]) { return [ox+k*(ca*x+sa*y), oy+k*(se*(sa*x-ca*y)-ce*z)]; }
    function line(a,b,color,width=1) {
      g.strokeStyle=color; g.lineWidth=width; g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke();
    }
    function circle(x,y,r,color) {
      g.beginPath(); g.arc(x,y,r,0,PI*2); g.fillStyle=color; g.fill();
    }
    const tcp = project(pose.tcp), foot = project([pose.tcp[0],pose.tcp[1],0]);
    if (!mini) {
      // Ground plane. Each minor grid cell is 50 mm in base_link.
      const extent = Math.min(6000, Math.ceil(Math.max(w,h)/k*2/50)*50);
      for (let d=-extent; d<=extent; d+=50) {
        const color = d%250 ? "#647b8d21" : "#647b8d38";
        line(project([d,-extent,0]),project([d,extent,0]),color,.85);
        line(project([-extent,d,0]),project([extent,d,0]),color,.85);
      }
      const fade=g.createLinearGradient(0,0,0,h*.8);
      fade.addColorStop(0,"#f1f5f8"); fade.addColorStop(.28,"#f1f5f8e6"); fade.addColorStop(1,"#f1f5f800");
      g.fillStyle=fade; g.fillRect(0,0,w,h*.8);
      g.save(); g.translate(ox,oy); g.scale(k, Math.max(.07,se)*k);
      [102, 120].forEach((radius,i) => {
        g.beginPath(); g.arc(0,0,radius,0,2*PI);
        g.lineWidth=1.2/k; g.strokeStyle=i?"#1b867e45":"#1b867e75"; g.stroke();
      });
      g.restore();
      g.setLineDash([4,4]);
      line(tcp,foot,"#008f86a6",1.3);
      g.setLineDash([]);
      g.beginPath(); g.ellipse(foot[0],foot[1],12,12*se,0,0,2*PI);
      g.strokeStyle="#098f84"; g.stroke(); circle(...foot,2.2,"#098f84");
      if (path.length > 1) {
        g.beginPath(); path.forEach((v,i)=> i ? g.lineTo(...project(v)) : g.moveTo(...project(v)));
        g.strokeStyle="#078b88"; g.lineWidth=2; g.setLineDash([4,5]); g.stroke(); g.setLineDash([]);
        for (let i=0; i<path.length; i+=20) {
          const [x,y]=project(path[i]);
          circle(x,y,5,"white"); circle(x,y,3,"#078b88");
        }
      }
    }
    // Diffuse projected shadows stay on the ground as the user orbits.
    function shade(x,y,rad,alpha) {
      g.save(); g.translate(x,y); g.scale(rad,rad*Math.max(.13,se));
      const shadow=g.createRadialGradient(0,0,0,0,0,1);
      shadow.addColorStop(0,"rgba(29,48,59,"+alpha+")"); shadow.addColorStop(1,"#1d303b00");
      g.fillStyle=shadow; g.fillRect(-1,-1,2,2); g.restore();
    }
    shade(ox,oy,150*k,.38);
    for(const f of frames.slice(1,8)) shade(...project([f[3]+f[11]*.22,f[7],0]),(90+Math.abs(f[11])*.33)*k,.085);
    depth.fill(-Infinity); image.data.fill(0);
    for (const p of parts) {
      const v=p.pixels;
      for (let i=0; i<v.length; i+=3) {
        v[i]=(ox+v[i]*k)*scale; v[i+1]=(oy+v[i+1]*k)*scale; v[i+2]*=k*scale;
      }
      raster(p,depth,image,active>=0 && (active===p.link-1 || (active===6 && p.link>=8)));
    }
    ctx.putImageData(image,0,0);
    g.drawImage(buffer,0,0,w,h);
    if (!mini) {
      const [x,y]=tcp;
      circle(x,y,8,"#04988730"); circle(x,y,4.6,"#fff"); circle(x,y,3.2,"#019588");
      const center = [w-57,60];
      const axes = [[1,0,0,"#d25852","X"],[0,1,0,"#289c6e","Y"],[0,0,1,"#4575d2","Z"]];
      g.font="bold 11px sans-serif"; g.textAlign="center"; g.textBaseline="middle";
      for (const [a,b,c,color,label] of axes) {
        const dx=(ca*a+sa*b), dy=se*(sa*a-ca*b)-ce*c;
        if (Math.hypot(dx,dy)<.1) continue;
        const end=[center[0]+dx*26,center[1]+dy*26];
        line(center,end,color,2); circle(...end,2.8,color);
        g.fillStyle=color; g.fillText(label,center[0]+dx*38,center[1]+dy*38);
      }
      circle(...center,3.5,"#798899");
    }
    return {low};
  }

  const defaults = () => ({yaw:.52,pitch:.42,panX:0,panY:0,zoom:1});
  function thumbnail(canvas,q) {
    paint(canvas,RSKinematics.fk(q),defaults(),{mini:true});
  }
  function create(canvas, onClearance, onView=()=>{}) {
    let pose, opts={}, view=defaults(), drag, pending, last;
    function draw() {
      if (!pose) return;
      last=paint(canvas,pose,view,opts);
      if (last) onClearance(last.low);
    }
    function update(next, options) {
      pose=next; opts=options;
      if (!pending) pending=requestAnimationFrame(()=>{pending=0; draw();});
    }
    function zoom(factor) {
      view.zoom=Math.min(3,Math.max(.5,view.zoom*factor)); draw();
    }
    function setView(preset) {
      view=defaults();
      if (preset==="top") { view.pitch=PI/2; view.yaw=0; }
      if (preset==="front") { view.pitch=.001; view.yaw=0; }
      if (preset==="side") { view.pitch=.001; view.yaw=PI/2; }
      onView(preset);
      draw();
    }
    canvas.addEventListener("pointerdown",e=>{
      if(!pose) return;
      canvas.setPointerCapture(e.pointerId);
      drag={x:e.clientX,y:e.clientY,pan:e.button===2||e.shiftKey};
    });
    canvas.addEventListener("pointermove",e=>{
      if(!drag) return;
      const dx=e.clientX-drag.x, dy=e.clientY-drag.y; drag.x=e.clientX; drag.y=e.clientY;
      if (!dx && !dy) return;
      if(drag.pan) { view.panX+=dx; view.panY+=dy; }
      else {
        view.yaw-=dx*.009; view.pitch=Math.min(PI/2,Math.max(.01,view.pitch+dy*.008));
        view.bounds=null;
        if (!drag.rotated) { drag.rotated=true; onView(""); }
      }
      update(pose,{...opts,moving:true});
    });
    canvas.addEventListener("lostpointercapture",()=>{drag=null; update(pose,{...opts,moving:false});});
    canvas.addEventListener("contextmenu",e=>e.preventDefault());
    canvas.addEventListener("wheel",e=>{e.preventDefault(); zoom(Math.exp(-.001*e.deltaY));},{passive:false});
    canvas.addEventListener("dblclick",()=>setView("iso"));
    new ResizeObserver(draw).observe(canvas);
    return {update,zoom,setView};
  }
  globalThis.RSScene=Object.freeze({create,thumbnail});
})();
