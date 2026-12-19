// Display only. The caller supplies measured heights and decides when a step is complete.
(() => {
  "use strict";
  const teal = "#006f5c", ink = "#12353c", muted = "#4e6f75", amber = "#935000";
  const finite = Number.isFinite;
  const clamp = (n, lo, hi) => Math.min(hi,Math.max(lo,n));
  const mm = n => finite(n) ? Math.round(n)+" mm" : "—";
  const signed = n => (n>0 ? "+" : "")+mm(n);

  function label(c, text, x, y, size, color, align="left", weight=600) {
    c.font = weight+" "+size+'px system-ui, "Microsoft YaHei", "Noto Sans CJK SC", sans-serif';
    c.textAlign = align;
    c.textBaseline = "middle";
    c.fillStyle = color;
    c.fillText(text,x,y);
  }
  function line(c,x,y,x2,y2,color,width=1) {
    c.strokeStyle = color;
    c.lineWidth = width;
    c.beginPath(); c.moveTo(x,y); c.lineTo(x2,y2); c.stroke();
  }
  function dot(c,x,y,r,color) {
    c.beginPath(); c.arc(x,y,r,0,Math.PI*2);
    c.fillStyle = color; c.fill();
  }
  function corners(c,x,y,w,h,arm,color,width) {
    for (const i of [0,1]) for (const j of [0,1]) {
      const a = x+i*w, b = y+j*h;
      line(c,a,b,a+(1-i*2)*arm,b,color,width);
      line(c,a,b,a,b+(1-j*2)*arm,color,width);
    }
  }

  function table(c,w,h,u,fresh,collecting) {
    const color = fresh ? teal : muted;
    label(c,"空桌采集",18*u,23*u,17*u,ink);
    label(c,!collecting ? "按 S 开始" : fresh ? "请将手移出取景框" : "等待桌面画面",w-18*u,23*u,13*u,color,"right");
    const top = .30*h, bottom = .69*h;
    const surface = new Path2D();
    surface.moveTo(.21*w,top); surface.lineTo(.79*w,top);
    surface.lineTo(.91*w,bottom); surface.lineTo(.09*w,bottom); surface.closePath();
    c.fillStyle="#b6d6d3"; c.fillRect(.09*w,bottom,.82*w,6*u);
    c.fillStyle="#d6ede9"; c.fill(surface);
    for (let i=0;i<=10;i++) {
      line(c,w*(.21+.058*i),top,w*(.09+.082*i),bottom,"#aed4cf");
    }
    for (let i=0;i<6;i++) {
      const y=top+(bottom-top)*i/5, x=w*(.21-.024*i);
      line(c,x,y,w-x,y,"#aed4cf");
    }
    corners(c,w*.245,top-5*u,w*.51,bottom-top+10*u,15*u,color,2*u);
    const cy = (top+bottom)/2;
    line(c,w/2,cy-6*u,w/2,cy+6*u,color,2*u);
    line(c,w/2-6*u,cy,w/2+6*u,cy,color,2*u);
  }

  // Profile illustration, anchored at the measured wrist and palm. Finger shape
  // is illustrative, never used to infer extra measurements or motion.
  function profile(c,w,wy,py,u) {
    const x = .34*w, len = .37*w;
    c.save();
    c.translate(x,wy);
    const depth = Math.min(len/155,u);
    const pt = (a,b) => [a*len,(py-wy)*clamp(a/.46,0,1)+b*depth];
    const curve = (a,b,d,e,f,g) => c.bezierCurveTo(...pt(a,b),...pt(d,e),...pt(f,g));
    c.beginPath();
    c.moveTo(...pt(-.34,-15));
    curve(-.14,-14,-.07,-12,0,-12);
    curve(.15,-12,.23,-20,.46,-19);
    curve(.58,-18,.74,-16,.9,-14);
    curve(.99,-13,1,-7,.93,-6);
    curve(1.03,-6,1.03,1,.95,2);
    curve(.8,3,.74,2,.66,4);
    curve(.49,10,.21,14,.05,12);
    curve(-.07,11,-.19,16,-.34,16);
    c.closePath();
    const skin = c.createLinearGradient(0,-18*depth,0,18*depth);
    skin.addColorStop(0,"#ffdfbd"); skin.addColorStop(1,"#eeb18c");
    c.fillStyle=skin; c.fill();
    c.strokeStyle="#b87551"; c.lineWidth=1.2*u; c.stroke();
    c.beginPath();
    c.moveTo(...pt(.6,-9)); curve(.75,-8,.81,-7,.93,-6);
    c.moveTo(...pt(.27,5)); curve(.39,10,.57,9,.68,4);
    curve(.74,1,.7,-3,.64,-2); curve(.54,0,.49,-3,.43,-4);
    c.stroke();
    c.fillStyle="#167d73";
    c.fillRect(-.59*len,-19*depth,.38*len,38*depth);
    c.fillStyle="#0e564f";
    c.fillRect(-.27*len,-19*depth,.06*len,38*depth);
    for (let i=0;i<4;i++) {
      const dx=(-.24+.022*i)*len;
      line(c,dx,-18*depth,dx,18*depth,"#87cfc2",u);
    }
    c.restore();
  }

  function chart(c,w,h,u,s) {
    const palmPhase = s.phase==="palm";
    const base = s.baseline_mm, lift = s.lift_mm, tol = s.tolerance_mm;
    const goal = palmPhase ? s.reference_mm : finite(base) ? base+lift : null;
    const wrist = s.fresh && finite(s.wrist_mm) ? s.wrist_mm : null;
    const palm = s.fresh && finite(s.palm_mm) ? s.palm_mm : null;
    const current = palmPhase ? palm : wrist;
    const inBand = !palmPhase && finite(current) && finite(goal) && Math.abs(current-goal)<=tol;
    const edge = 18*u;
    label(c,palmPhase?"掌心离桌":s.phase==="done"?"完成时腕高":"腕部离桌",edge,16*u,13*u,muted);
    label(c,mm(current),edge,38*u,23*u,ink,"left",750);
    label(c,palmPhase?"掌心参考高度":"自主抬腕目标",w-edge,16*u,13*u,muted,"right");
    // Palm scoring compares optical depth, so only wrist lift has a height tolerance.
    const target = palmPhase ? (finite(goal) ? mm(goal) : "等待参考值") : "+"+lift+" ± "+tol+" mm";
    label(c,target,w-edge,38*u,17*u,palmPhase?ink:inBand?teal:amber,"right");

    // Both traces and the reference band use the same height scale above the desk.
    const floor = h-51*u, top = 69*u, start=.105*w, end=w-edge;
    const ceiling = Math.max(100, Math.ceil(((goal??lift)+tol+15)/20)*20,
      (wrist??0)+20, (palm??0)+20);
    const at = v => floor-clamp(v/ceiling,0,1)*(floor-top);
    for (const f of [1,.75,.5,.25]) {
      const y = at(ceiling*f);
      line(c,start,y,end,y,"#d4e5e6");
      if (f===1 || f===.5) label(c,Math.round(ceiling*f),start-6*u,y,11*u,muted,"right");
    }
    if (palmPhase && finite(goal)) {
      const y=at(goal);
      c.setLineDash([5*u,4*u]); line(c,start,y,end,y,"#6e8891",u); c.setLineDash([]);
      label(c,"参考 "+Math.round(goal),end,y-10*u,12*u,muted,"right");
    } else if (finite(goal)) {
      const y = at(goal);
      c.fillStyle = inBand ? "#20be9140" : "#f8b4444d";
      c.fillRect(start,at(goal+tol),end-start,at(goal-tol)-at(goal+tol));
      c.setLineDash([5*u,4*u]);
      line(c,start,y,end,y,inBand?"#158c72":"#cb7c0e",1.3*u);
      c.setLineDash([]);
      label(c,"目标 "+Math.round(goal),end,y-10*u,12*u,inBand?teal:amber,"right");
    }
    if (finite(base) && !palmPhase) {
      const y=at(base);
      c.setLineDash([3*u,4*u]); line(c,start,y,end,y,"#6e8891",u); c.setLineDash([]);
      label(c,"起点 "+Math.round(base),end,y-9*u,12*u,muted,"right");
    }
    if (finite(current)) {
      const wy=at(wrist??palm), py=at(palm??wrist);
      c.save();
      c.beginPath(); c.rect(0,0,w,floor); c.clip();
      profile(c,w,wy,py,u);
      c.restore();
    } else {
      const y=(floor+top)/2;
      c.fillStyle="#f1f8f8";
      c.fillRect(.25*w,y-16*u,.50*w,32*u);
      label(c,!s.fresh ? "等待新画面" : palmPhase?"等待掌心高度":"等待腕部高度",
        w/2,y,14*u,muted,"center");
    }
    c.fillStyle="#c4d9d9";
    c.fillRect(start,floor,end-start,7*u);
    line(c,start,floor,end,floor,"#547879",2*u);
    label(c,"0",start-6*u,floor,11*u,muted,"right");
    label(c,"桌面",end,floor+15*u,11*u,muted,"right");
    if (finite(current)) {
      const x=w*(palmPhase ? .34+.37*.46 : .34), y=at(current);
      dot(c,x,y,9*u,"#ffffff");
      dot(c,x,y,7*u,palmPhase?teal:"#6451b6");
      dot(c,x,y,3*u,"#ffffff");
    }
  }

  // The download and the projector use the same vector drawing. Only numbers
  // from the completed session are interpolated, never camera pixels or IDs.
  window.deskResultSvg = function(r) {
    if (!r || ![r.count,r.raised_mm,r.target_mm,r.tolerance_mm,r.duration_ms].every(finite)) return null;
    const rows=r.lift_trace, target=r.target_mm, tol=r.tolerance_mm;
    if (!Array.isArray(rows) || rows.length<2 || rows.length>122 ||
        !rows.every((p,i)=>Array.isArray(p) && p.length===2 && p.every(finite) &&
          (i ? p[0]>rows[i-1][0] : p[0]===0 && p[1]===0))) return null;
    const [duration,last]=rows[rows.length-1];
    if (last!==r.raised_mm || duration>r.duration_ms) return null;
    const ys=rows.map(p=>p[1]), low=Math.floor(Math.min(0,...ys)/10)*10;
    const high=Math.ceil((Math.max(target+tol,...ys)+3)/10)*10;
    const x=t=>+(76+774*t/duration).toFixed(2);
    const y=v=>+(395-170*(v-low)/(high-low)).toFixed(2);
    const txt=(a,b,s,size,color=ink,weight=600,anchor="start")=>
      '<text x="'+a+'" y="'+b+'" font-size="'+size+'" fill="'+color+'" font-weight="'+weight+
      '" text-anchor="'+anchor+'">'+s+'</text>';
    const sec=ms=>(ms/1000).toFixed(1)+" s";
    const svg=[
      '<svg xmlns="http://www.w3.org/2000/svg" width="1800" height="1000" viewBox="0 0 900 500" font-family="system-ui, Microsoft YaHei, Noto Sans CJK SC, sans-serif">',
      '<title>BayHack 掌心定位与自主抬腕测量结果</title>',
      '<rect width="900" height="500" fill="#f8fcfb"/>',
      '<rect width="900" height="58" fill="#103538"/>',
      txt(34,39,"BayHack   /   RGB-D",27,"#a4f6db",750),
      txt(866,38,"掌心定位与自主抬腕",24,"#ffffff",600,"end"),
      txt(34,98,"实测抬升量",23,muted),
      txt(34,155,r.raised_mm.toFixed(1)+" mm",46,teal,800),
      txt(290,98,"目标及容差",23,muted),
      txt(290,151,+target.toFixed(2)+" ± "+(+tol.toFixed(2))+" mm",29),
      txt(555,98,"掌心命中",23,muted),txt(555,151,r.count+" 个",32),
      txt(866,98,"本轮用时",23,muted,600,"end"),txt(866,151,sec(r.duration_ms),32,ink,600,"end"),
      txt(34,201,"抬升量（mm）",21,muted),
      '<rect x="707" y="185" width="30" height="16" rx="3" fill="#9ee8cb"/>',
      txt(750,201,"目标范围",21,muted),
      '<rect x="76" y="'+y(target+tol)+'" width="774" height="'+(y(target-tol)-y(target+tol))+'" fill="#b9f1dc"/>',
      '<path d="M76 '+y(target)+'h774" stroke="#16886c" stroke-width="2" stroke-dasharray="8 8"/>'
    ];
    for (const v of [low,(low+high)/2,high]) {
      svg.push('<path d="M76 '+y(v)+'h774" stroke="#c3d8d6" stroke-width="2"/>',
               txt(64,y(v)+7,v,21,muted,600,"end"));
    }
    // Match DeskSession.MAX_GAP_MS. Keep isolated points, including a final
    // sample after the log's 120-row limit. Never bridge a missing interval.
    let path="", gap=false;
    rows.forEach(([t,v],i)=>{
      const skip=i && t-rows[i-1][0]>250;
      if (skip) gap=true;
      path+=(i && !skip ? "L" : "M")+x(t)+" "+y(v);
      svg.push('<circle cx="'+x(t)+'" cy="'+y(v)+'" r="4" fill="'+teal+'"/>');
    });
    svg.push('<path d="'+path+'" stroke="'+teal+'" stroke-width="5" stroke-linejoin="round" fill="none"/>',
      '<circle cx="850" cy="'+y(last)+'" r="10" stroke="white" stroke-width="3" fill="'+teal+'"/>',
      txt(76,432,"0 s",21,muted),txt(463,432,"抬腕阶段用时",21,muted,600,"middle"),
      txt(850,432,sec(duration),21,muted,600,"end"),
      txt(450,480,"相机测量 · 自主抬腕 · 无机械臂接触"+(gap?" · 曲线断开处缺少连续样本":""),21,muted,500,"middle"),
      '</svg>');
    return svg.join("");
  };

  window.paintDesk = function(canvas,state) {
    const {width:w,height:h}=canvas.getBoundingClientRect();
    if (!w || !h) return;
    const dpr=Math.min(window.devicePixelRatio || 1,2);
    const W=Math.round(w*dpr), H=Math.round(h*dpr);
    if (canvas.width!==W) canvas.width=W;
    if (canvas.height!==H) canvas.height=H;
    const c=canvas.getContext("2d"), u=clamp(Math.min(w/440,h/260),.84,1.4);
    c.save();
    c.setTransform(W/w,0,0,H/h,0,0);
    c.lineCap=c.lineJoin="round";
    const card=state.resultImage;
    if (card?.naturalWidth) {
      const scale=Math.min(w/card.naturalWidth,h/card.naturalHeight);
      const width=scale*card.naturalWidth, height=scale*card.naturalHeight;
      c.fillStyle="#f8fcfb"; c.fillRect(0,0,w,h);
      c.drawImage(card,(w-width)/2,(h-height)/2,width,height);
      c.restore();
      return;
    }
    const bg=c.createLinearGradient(0,0,0,h);
    bg.addColorStop(0,"#f8fcfb"); bg.addColorStop(1,"#e9f4f4");
    c.fillStyle=bg; c.fillRect(0,0,w,h);
    if (state.phase==="table") table(c,w,h,u,state.fresh,state.collecting);
    else chart(c,w,h,u,state);

    const labels={table:"空桌确认",palm:"掌心 "+state.index+" / "+state.count,
      rest:"腕部起点",lift:"抬腕保持",done:"抬腕完成",waiting:"等待测量"};
    const done=state.phase==="done";
    const progress=done ? 1 : state.fresh ? clamp(state.progress||0,0,1) : 0;
    const y=h-18*u, left=106*u, length=w-left-73*u;
    label(c,labels[state.phase]||"等待测量",18*u,y,13*u,teal);
    line(c,left,y,left+length,y,"#c6dedb",7*u);
    if (progress>0) line(c,left,y,left+length*progress,y,"#008772",7*u);
    label(c,state.fresh||done ? Math.round(progress*100)+"%" : "—",w-18*u,y,13*u,ink,"right");
    c.restore();
  };

  window.deskOverlay = function(canvas,s) {
    const w=canvas.width, h=canvas.height, short=Math.min(w,h);
    if (!short) return;
    const c=canvas.getContext("2d"), u=short/425;
    c.save();
    c.setTransform(1,0,0,1,0,0);
    c.lineCap=c.lineJoin="round";
    if (s.phase==="table") {
      // Match the acquisition ROI in camera coordinates, independent of DPR.
      c.fillStyle="#02172166";
      c.beginPath(); c.rect(0,0,w,h); c.rect(.18*w,.22*h,.64*w,.56*h); c.fill("evenodd");
      c.strokeStyle="#d8fff6ac"; c.lineWidth=u;
      c.strokeRect(.18*w,.22*h,.64*w,.56*h);
      corners(c,.18*w,.22*h,.64*w,.56*h,23*u,"#63ffe0",4*u);
    } else if (s.phase==="palm" && s.target && s.radius>0) {
      const x=s.target[0]*w, y=s.target[1]*h, r=s.radius*short;
      for (const dir of [-1,1]) {
        const dx=x+dir*(r+18*u);
        for (const [width,color] of [[10,"#092a39da"],[5,"#dbfff9"]]) {
          c.beginPath();
          c.moveTo(dx-dir*6*u,y-.50*r);
          c.lineTo(dx,y-.34*r); c.lineTo(dx,y+.34*r);
          c.lineTo(dx-dir*6*u,y+.50*r);
          c.strokeStyle=color; c.lineWidth=width*u; c.stroke();
        }
      }
    } else if (s.fresh && s.wrist && finite(s.wrist_mm) && ["rest","lift","done"].includes(s.phase)) {
      // Raising a wrist can project to the same pixel. Only indicate height, not a 2D motion vector.
      const x=s.wrist[0]*w, y=s.wrist[1]*h;
      const verb=s.phase==="done" ? "已记录 " : "抬腕 ";
      const text=finite(s.baseline_mm) ? verb+signed(s.wrist_mm-s.baseline_mm) : "手腕起点";
      const unit=Math.max(u,Math.min(w/165,canvas.clientWidth ? .73*w/canvas.clientWidth : u));
      const width=131*unit, height=32*unit;
      const left=clamp(x<w/2 ? x+26*u : x-26*u-width,6*u,w-width-6*u);
      const top=clamp(y-height/2,6*u,h-height-6*u);
      line(c,x,y,left+width/2,top+height/2,"#dad6ff",1.5*u);
      dot(c,x,y,6*u,"#6451b6"); dot(c,x,y,3*u,"white");
      c.fillStyle="#12263aed"; c.fillRect(left,top,width,height);
      label(c,text,left+width/2,top+height/2,15*unit,"#ffffff","center");
    }
    c.restore();
  };
})();
