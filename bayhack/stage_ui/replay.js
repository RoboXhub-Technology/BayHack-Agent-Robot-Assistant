// Projected fingertip observations only. Lines between samples are visual interpolation.
(() => {
  "use strict";
  const TAU = 2*Math.PI;
  const colors = ["#5dffde", "#ffba55"];
  const midpoint = ([a,b]) => [(a[0]+b[0])/2, (a[1]+b[1])/2];
  const mix = (a,b,f) => [a[0]+(b[0]-a[0])*f, a[1]+(b[1]-a[1])*f];

  function line(c, a, b, ink, width=1) {
    c.beginPath();
    c.moveTo(...a);
    c.lineTo(...b);
    c.strokeStyle = ink;
    c.lineWidth = width;
    c.stroke();
  }

  function dot(c, [x,y], r, ink, stroke=0) {
    c.beginPath();
    c.arc(x,y,r,0,TAU);
    if (stroke) {
      c.lineWidth = stroke;
      c.strokeStyle = ink;
      c.stroke();
    } else {
      c.fillStyle = ink;
      c.fill();
    }
  }

  function field(c,x,y) {
    const fill = c.createRadialGradient(x,y,0,x,y,460);
    fill.addColorStop(0,"#0b4452");
    fill.addColorStop(.55,"#082b3d");
    fill.addColorStop(1,"#041423");
    c.fillStyle = fill;
    c.fillRect(0,0,640,480);
    for (let i=0; i<=640; i+=64) line(c,[i,0],[i,480],"#83cbd316");
    for (let i=0; i<=480; i+=60) line(c,[0,i],[640,i],"#83cbd316");
    c.fillStyle = "#82d8e940";
    for (let i=0; i<640; i+=16) {
      for (let j=0; j<480; j+=15) c.fillRect(i-.65,j-.65,1.3,1.3);
    }
    // Fine sight lines through the current midpoint.
    line(c,[0,y],[640,y],"#a4f6e734");
    line(c,[x,0],[x,480],"#a4f6e734");
    for (const dir of [-1,1]) {
      const a=320+dir*308, b=240+dir*228;
      line(c,[a,y],[a-dir*8,y],"#7cecde",2);
      line(c,[x,b],[x,b-dir*8],"#7cecde",2);
    }
  }

  function trail(c,samples,index,points,progress) {
    samples.forEach(({tips},i)=>{
      const p = midpoint(tips);
      if (i<index || (i===index && (!index || progress===1))) {
        dot(c,p,5,"#5dffde70",1.3);
        dot(c,p,2.1,"#5dffde");
      } else {
        dot(c,p,3.8,"#9cbfd98c",1.3);
      }
    });
    const origin = Math.max(0,index-3);
    points.forEach((tip,j)=>{
      c.save();
      for (let i=origin+1; i<=index; ++i) {
        const from = samples[i-1].tips[j];
        const to = i===index ? tip : samples[i].tips[j];
        c.globalAlpha = [.76,.41,.19][index-i];
        line(c,from,to,colors[j],1.6);
        dot(c,from,2.7,colors[j]);
      }
      if (index && progress<1) {
        const next = samples[index].tips[j];
        c.globalAlpha = .68;
        c.setLineDash([3,5]);
        line(c,tip,next,colors[j],1.2);
        c.setLineDash([]);
        dot(c,next,5,colors[j],1.5);
      }
      c.restore();
    });
  }

  function reticle(c,points,x,y,time) {
    const [a,b]=points;
    const angle=Math.atan2(a[1]-b[1],a[0]-b[0]);
    const span=Math.hypot(a[0]-b[0],a[1]-b[1]);
    const r=Math.max(32,span/2+17);
    dot(c,[x,y],r,"#90fff94d",1);
    const phase=time*.36;
    for (let k=0;k<4;++k) {
      const turn=phase+k*Math.PI/2;
      c.beginPath(); c.arc(x,y,r+4,turn,turn+.42);
      c.strokeStyle="#bafff5"; c.lineWidth=2; c.stroke();
    }
    line(c,a,b,"#dffcffab",2);
    const pad = Math.max(3, Math.min(9,span*.31));
    dot(c,[x,y],pad*.35,"#ffffff");
    points.forEach((p,i)=>{
      const color=colors[i], dir=angle+i*Math.PI;
      const label=[x+(r+16)*Math.cos(dir),y+(r+16)*Math.sin(dir)];
      const glow=c.createRadialGradient(...p,0,...p,23);
      glow.addColorStop(0,color+"91");
      glow.addColorStop(1,color+"00");
      dot(c,p,23,glow);
      line(c,p,label,color+"8e");
      dot(c,p,pad,"#092a3b");
      dot(c,p,pad,color,2);
      dot(c,p,pad*.45,color);
      dot(c,label,10,"#031624");
      dot(c,label,10,color+"b0",1);
      c.textAlign="center";
      c.fillStyle=color;
      c.fillText(i?"B":"A",...label);
    });
  }

  window.paintReplay = function(canvas,{samples,index,progress,time}) {
    const {width,height}=canvas.getBoundingClientRect();
    const dpr=Math.min(2,window.devicePixelRatio || 1);
    const w=Math.round(width*dpr), h=Math.round(height*dpr);
    if (!w || !h) return;
    if (canvas.width!==w) canvas.width=w;
    if (canvas.height!==h) canvas.height=h;
    const c=canvas.getContext("2d");
    c.save();
    c.setTransform(w/640,0,0,h/480,0,0);
    c.lineCap="round";
    c.textBaseline="middle";
    c.font='600 13px system-ui, "Microsoft YaHei", sans-serif';
    const current=samples[index], previous=samples[index-1];
    if (current) {
      const points=current.tips.map((p,j)=>previous?mix(previous.tips[j],p,progress):p);
      const [x,y]=midpoint(points);
      field(c,x,y);
      trail(c,samples,index,points,progress);
      reticle(c,points,x,y,time);
    } else field(c,320,240);
    c.textAlign="left";
    c.font='600 '+Math.min(18,Math.max(13,7200/width))+'px system-ui, "Microsoft YaHei", sans-serif';
    c.fillStyle="#e1fff9";
    c.fillText("仿真回放  ·  点间插值",24,26);
    const keys=["指尖 A","指尖 B","已采中点","待采中点"];
    keys.forEach((key,i)=>{
      const x=26+i*102;
      const color=i===3?"#a4c7db":colors[i] || colors[0];
      dot(c,[x,450],4,color,i>=2?1.5:0);
      if (i===2) dot(c,[x,450],1.6,color);
      c.fillStyle="#d6e5ec";
      c.fillText(key,x+11,450);
    });
    c.restore();
  };
})();
