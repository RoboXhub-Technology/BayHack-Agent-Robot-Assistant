(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const el = (tag, cls, text) => {
    const node = document.createElement(tag);
    if (cls) node.className = cls;
    if (text !== undefined) node.textContent = text;
    return node;
  };
  const icons = {
    shield:"M12 2 4 5v6c0 5 4 9 8 11 4-2 8-6 8-11V5Z M8.5 11.5l2.4 2.4L16 9",
    help:"M22 12a10 10 0 1 1-20 0 10 10 0 1 1 20 0 M9 9a3 3 0 1 1 4.5 2.6C12 12.5 12 13 12 14 M12 17h.01",
    info:"M22 12a10 10 0 1 1-20 0 10 10 0 1 1 20 0 M12 11v5m0-9h.01",
    upload:"M12 16V3m-5 5 5-5 5 5M4 15v5h16v-5", download:"M12 3v13m-5-5 5 5 5-5M4 16v4h16v-4",
    down:"m6 9 6 6 6-6", plus:"M12 4v16M4 12h16",minus:"M4 12h16",close:"M6 6l12 12M6 18 18 6",
    cube:"m12 2 9 5v10l-9 5-9-5V7Z M3 7l9 5 9-5m-9 5v10",
    fit:"M3 9V4h5m8 0h5v5M3 15v5h5m8 0h5v-5", path:"M8 6a2.5 2.5 0 1 0-5 0 2.5 2.5 0 1 0 5 0M8 6h9a3 3 0 0 1 0 6H7a3 3 0 0 0 0 6h9m5 0a2.5 2.5 0 1 1-5 0 2.5 2.5 0 1 1 5 0",
    cross:"M12 2v5m0 10v5M2 12h5m10 0h5M19 12a7 7 0 1 1-14 0 7 7 0 1 1 14 0",
    mouse:"M5 9a7 7 0 0 1 14 0v6a7 7 0 0 1-14 0ZM12 6v4",
    sliders:"M3 6h6m4 0h8M3 12h12m4 0h2M3 18h3m4 0h11 M13 6a2 2 0 1 0-4 0 2 2 0 1 0 4 0 M19 12a2 2 0 1 0-4 0 2 2 0 1 0 4 0 M10 18a2 2 0 1 0-4 0 2 2 0 1 0 4 0",
    reset:"M4 11a8 8 0 1 1 2 7M4 4v7h7",list:"M9 5h12M9 12h12M9 19h12 M3 5h1M3 12h1M3 19h1",
    loop:"M4 11V8a3 3 0 0 1 3-3h13m-4-3 4 3-4 3M20 13v3a3 3 0 0 1-3 3H4m4-3-4 3 4 3",
    more:"M5 12h.01M12 12h.01M19 12h.01", play:"M6 4v16l13-8Z",pause:"M6 5h4v14H6ZM14 5h4v14h-4Z",stop:"M5 5h14v14H5Z"
  };
  function icon(name, node=el("i")) {
    const ns="http://www.w3.org/2000/svg";
    const svg=document.createElementNS(ns,"svg"), p=document.createElementNS(ns,"path");
    svg.setAttribute("viewBox","0 0 24 24");
    svg.setAttribute("aria-hidden","true");
    p.setAttribute("d",icons[name]);
    p.setAttribute("fill",["play","stop","pause"].includes(name)?"currentColor":"none");
    p.setAttribute("stroke","currentColor");
    p.setAttribute("stroke-width",name==="more"?"4":"1.8");
    p.setAttribute("stroke-linecap","round"); p.setAttribute("stroke-linejoin","round");
    svg.append(p); node.replaceChildren(svg);
    return node;
  }
  document.querySelectorAll("[data-icon]").forEach(node=>icon(node.dataset.icon,node));
  function button(label, fn, cls="", glyph="") {
    const b=el("button",cls,label);
    if (glyph) b.prepend(icon(glyph));
    b.onclick=fn;
    return b;
  }
  function pressed(b,on) { b.setAttribute("aria-pressed",String(on)); }
  let timer;
  function notice(message) {
    clearTimeout(timer);
    $("notice").textContent=message;
    $("notice").hidden=false;
    timer=setTimeout(()=>{$("notice").hidden=true;},3600);
  }
  const menu=$("menu");
  function closeMenu(){ menu.hidden=true; }
  function dropdown(anchor,items) {
    menu.replaceChildren();
    for(const [name,fn,danger] of items) {
      menu.append(button(name,()=>{closeMenu();fn();},danger?"danger-text":""));
    }
    const rect=anchor.getBoundingClientRect();
    menu.hidden=false;
    menu.style.left=Math.max(8,Math.min(innerWidth-menu.offsetWidth-8,rect.right-menu.offsetWidth))+"px";
    menu.style.top=(rect.bottom+menu.offsetHeight+6>innerHeight ? Math.max(8,rect.top-menu.offsetHeight-6) : rect.bottom+6)+"px";
    menu.firstChild.focus();
  }
  document.addEventListener("pointerdown",e=>{if (!menu.contains(e.target)) closeMenu();});
  document.addEventListener("keydown",e=>{if(e.key==="Escape") closeMenu();});
  window.addEventListener("resize",closeMenu);
  window.addEventListener("scroll",closeMenu,true);

  const modal=$("modal");
  $("dismiss").onclick=$("cancel").onclick=()=>modal.close();
  function dialog(title,content,action,accept,danger=false) {
    $("modalTitle").textContent=title;
    $("content").replaceChildren(...content.map(x=>typeof x==="string"?el("p","",x):x));
    $("error").textContent="";
    $("ok").textContent=action;
    $("ok").classList.toggle("danger",danger);
    $("cancel").hidden=!accept;
    $("ok").onclick=()=>{
      try { if (accept) accept(); modal.close(); }
      catch(e) { $("error").textContent=e.message; }
    };
    modal.showModal();
  }
  $("help").onclick=()=>dialog("离线示教器使用说明",[
    "拖动模型旋转视角，滚轮缩放，按住 Shift 拖动平移。双击恢复立体视角。右侧轨迹按钮显示已保存点位间的末端路径。",
    "拖动滑杆、按加减键或直接输入数值。夹爪始终以电机弧度显示，开度按 0–5 rad 线性近似。末端坐标对应 gripper_end。",
    "点击卡片载入点位。调节后可另存或更新所选，点位菜单可改名、调时、排序或删除。时长表示到下一点的用时，单次播放在末点停留，循环时回到首点。",
    "导出仅包含保存的点位。关闭窗口前请导出 JSON。可导入虚拟点位文件或已有的健康状态快照。页面不会读取实时设备或控制机械臂。",
    "简化模型不含柔性形变、动力学和碰撞检测。基座平面提示仅供几何参考，不能据此判断真机运动安全。",
    "模型源自 Seeed Studio reBot Arm B601-RS（CERN-OHL-W-2.0）。来源与许可见页面源码。"
  ],"知道了");

  const DEG=Math.PI/180;
  const labels=["基座旋转","肩部俯仰","肘部俯仰","腕部俯仰","腕部偏转","末端旋转","夹爪开度"];
  const {limits,fk}=RSKinematics;
  const examples=[
    ["初始姿态",[0,68,58,-32,0,85],4,2],
    ["左侧观察",[-36,78,50,-6,16,48],3.5,2.5],
    ["右侧观察",[30,64,78,-42,-14,36],1.2,2]
  ].map(([name,angles,opening,seconds])=>({name,q:[...angles.map(v=>v*DEG),opening],seconds}));
  let points=RSPoses.validate(examples), selected=0, q=points[0].q.slice();
  let example=true, dirty=false, edited=false, unit="deg", step=1, track=false;
  let path=[], sweep=[], play=null, loop=false, hover=-1;
  const scene=RSScene.create($("arm"), low=>{
    $("warning").hidden=low>=-1;
    if(low < -1) $("warning").textContent="模型低于基座平面 "+Math.abs(low).toFixed(1)+" mm";
  },markView);
  const controls=[];
  const asUnit=i=>i===6||unit==="rad"?1:DEG;
  const suffix=i=>asUnit(i)===1?"rad":"°";
  const precision=i=>asUnit(i)===1?4:2;
  const format=(v,i)=>String(+((v/asUnit(i)).toFixed(precision(i))));
  const stepSize=i=>i===6||unit==="rad"?[.01,.05,.1][step]:[.5,1,2][step]*DEG;
  function refresh(moving=false) {
    const pose=fk(q);
    scene.update(pose,{active:hover, moving, path:track?path:[], sweep:track||play?sweep:null, playing:!!play});
    ["x","y","z"].forEach((id,i)=>{$(id).textContent=(+pose.tcp[i].toFixed(1)).toFixed(1);});
    controls.forEach(({range,num,sign,less,more,extra},i)=>{
      const [min,max]=limits[i], ratio=(q[i]-min)/(max-min);
      range.value=String(q[i]);
      range.style.setProperty("--fill",(ratio*100)+"%");
      if(document.activeElement!==num) num.value=format(q[i],i);
      sign.textContent=suffix(i);
      if(i===6) extra.textContent=Math.round(ratio*100)+"%";
      num.title=range.title="范围 "+format(min,i)+" 至 "+format(max,i)+" "+suffix(i);
      range.setAttribute("aria-valuetext",format(q[i],i)+" "+suffix(i));
      less.disabled=!!play||q[i]<=min;
      more.disabled=!!play||q[i]>=max;
      extra.title="每步 "+format(stepSize(i),i)+" "+suffix(i);
    });
    $("update").hidden=selected<0||!edited||!!play;
    $("dirty").textContent=play?"仅在屏幕中预览":edited?"当前姿态尚未保存":dirty?"点位已修改 · 请导出保存":"";
  }
  function changeJoint(i,value,dragging=false) {
    const [min,max]=limits[i];
    if(!Number.isFinite(value)||value<min||value>max) {
      notice(labels[i]+"范围 "+format(min,i)+" 至 "+format(max,i)+" "+suffix(i));
    } else {
      q[i]=value;
      edited=differs();
    }
    refresh(dragging);
  }
  labels.forEach((name,i)=>{
    const row=el("div","joint-row"), head=el("div","row"), label=el("label","joint-label");
    const extra=el("small");
    label.htmlFor="value"+i;
    label.append(el("b","",i===6?"G":"J"+(i+1)),name,extra);
    const field=el("div","number"), num=el("input"), sign=el("span");
    num.id=label.htmlFor; num.inputMode="decimal"; num.autocomplete="off"; num.maxLength=16;
    num.onfocus=()=>num.select();
    num.onkeydown=e=>{
      if(e.key==="Escape") {num.value=format(q[i],i);num.blur();}
      if(e.key==="Enter") num.blur();
    };
    num.onchange=()=>{
      const s=num.value.trim();
      if(s!==format(q[i],i)) {
        const value=/^[+-]?(?:\d+\.?\d*|\.\d+)$/.test(s)?Number(s):NaN;
        const bound=limits[i].find(x=>Number(format(x,i))===value);
        changeJoint(i,bound??value*asUnit(i));
      }
      num.value=format(q[i],i);
    };
    field.append(num,sign); head.append(label,field);
    const rail=el("div","rail"),range=el("input");
    const [min,max]=limits[i];
    function nudge(dir) { changeJoint(i,Math.max(min,Math.min(max,q[i]+dir*stepSize(i)))); }
    const less=button("",()=>nudge(-1),"","minus"), more=button("",()=>nudge(1),"","plus");
    less.setAttribute("aria-label","减小"+name); more.setAttribute("aria-label","增大"+name);
    range.type="range"; range.min=min; range.max=max; range.step="any";
    range.setAttribute("aria-label",name);
    range.oninput=()=>changeJoint(i,Number(range.value),true);
    range.onchange=()=>refresh();
    range.onkeydown=e=>{
      if(["ArrowRight","ArrowUp","ArrowLeft","ArrowDown"].includes(e.key)) {
        e.preventDefault();nudge(["ArrowRight","ArrowUp"].includes(e.key)?1:-1);
      }
    };
    row.onpointerenter=()=>{ if(!play){hover=i;refresh();} };
    row.onpointerleave=()=>{hover=-1;refresh();};
    rail.append(less,range,more);row.append(head,rail);$("joints").append(row);
    controls.push({range,num,sign,less,more,extra});
  });
  function units() {
    document.querySelectorAll("[data-unit]").forEach(b=>pressed(b,b.dataset.unit===unit));
    const steps=unit==="deg"?["0.5°","1°","2°"]:["0.01","0.05","0.1"];
    $("steps").replaceChildren(...steps.map((s,i)=>{
      const b=button(s,()=>{step=i;units();});
      b.title="夹爪步长 "+[.01,.05,.1][i]+" rad"; pressed(b,i===step);return b;
    }));
    refresh();
  }
  document.querySelectorAll("[data-unit]").forEach(b=>b.onclick=()=>{unit=b.dataset.unit;units();});
  function markView(name) {
    document.querySelectorAll("[data-view]").forEach(b=>pressed(b,b.dataset.view===name));
  }
  function view(name) { scene.setView(name); }
  document.querySelectorAll("[data-view]").forEach(b=>b.onclick=()=>view(b.dataset.view));
  $("fit").onclick=()=>view("iso");
  $("zoomIn").onclick=()=>scene.zoom(1.2);
  $("zoomOut").onclick=()=>scene.zoom(1/1.2);
  $("trace").onclick=()=>{track=!track;pressed($("trace"),track);refresh();};
  $("reset").onclick=()=>{
    discardDraft(()=>{
      q=examples[0].q.slice(); edited=differs();refresh(); notice("已恢复初始预览姿态，已存点位保持不变");
    });
  };


  const id=i=>String(i+1).padStart(2,"0");
  const total=()=>points.reduce((sum,p)=>sum+p.seconds,0);
  const differs=()=>selected<0||points[selected].q.some((x,j)=>Math.abs(x-q[j])>1e-8);
  function discardDraft(fn) {
    if (!edited) return fn();
    dialog("放弃当前调节？",["当前姿态还没有保存。继续会丢失这次调节。"],"放弃并继续",fn,true);
  }
  function rebuildPath() {
    sweep=[];
    if (points.length) {
      sweep.push(fk(points[0].q));
      const n=points.length-(loop?0:1);
      for(let i=0;i<n;i++) {
        const a=points[i], b=points[(i+1)%points.length];
        for(let j=1;j<=20;j++) sweep.push(fk(RSPoses.interpolate(a.q,b.q,j/20)));
      }
    }
    path=sweep.map(frame=>frame.tcp);
  }
  function highlight(index) {
    const list=$("points");
    for(const [i,card] of list.querySelectorAll(".point").entries()) {
      card.classList.toggle("active",i===index);
      pressed(card.firstChild,i===index);
      if(i!==index) continue;
      const left=card.offsetLeft-list.offsetLeft;
      if(left<list.scrollLeft) list.scrollLeft=left;
      if(left+card.offsetWidth>list.scrollLeft+list.clientWidth) {
        list.scrollLeft=left+card.offsetWidth-list.clientWidth;
      }
    }
  }
  function loadPose(i) {
    selected=i; q=points[i].q.slice(); edited=false;
    highlight(i);refresh();
  }
  function renderPoints() {
    const list=$("points");
    list.replaceChildren();
    points.forEach(({name,seconds},i)=>{
      const card=el("div","point"), meta=el("span","meta"), canvas=el("canvas");
      meta.append(el("span","id","P"+id(i)),el("strong","",name),el("small","",seconds+" s"));
      const select=button("",()=>discardDraft(()=>loadPose(i)),"select");
      select.title=name;select.append(canvas,meta);
      const more=button("",()=>pointMenu(more,i),"icon","more");
      more.title="编辑 "+name;more.setAttribute("aria-label",more.title);
      card.append(select,more);list.append(card);
    });
    const add=button("新增点位",()=>editPoint(),"add-point","plus");
    list.append(add);
    $("count").textContent=points.length;
    $("example").hidden=!example;
    $("time").textContent=total().toFixed(1)+" s";
    $("play").disabled=points.length<2;
    $("play").title=points.length<2?"至少需要两个点位":"从首点开始预览";
    $("export").disabled=points.length===0;
    [add,$("add")].forEach(b=>b.disabled=points.length>=60);
    // Lay out all the cards before reading canvas sizes.
    list.querySelectorAll("canvas").forEach((canvas,i)=>RSScene.thumbnail(canvas,points[i].q));
    rebuildPath();highlight(selected);refresh();
  }
  function changeList(next,index,keepDraft=false) {
    points=RSPoses.validate(next);
    selected=index;
    if(!keepDraft) {
      edited=false;
      if(index>=0) q=points[index].q.slice();
    }
    example=false; dirty=true;
    renderPoints();
  }
  function editPoint(i=points.length) {
    const current=points[i], name=el("input"), seconds=el("input");
    const a=el("label","","点位名称"), b=el("label","","预览时长（秒）");
    let num=i;
    while(points.some(p=>p.name==="点位 "+id(num))) num++;
    name.value=current?.name??("点位 "+id(num));name.maxLength=48;
    seconds.type="number"; seconds.min="0.5";seconds.max="30";seconds.step="any";
    seconds.value=current?.seconds??2;
    a.append(name); b.append(seconds);
    dialog(current?"编辑点位":"保存当前点位",[a,b,"时长范围为 0.5 至 30 秒，表示过渡到下一点的用时。末点在单次播放时停留，循环时过渡到首点。"],"保存",()=>{
      const next=points.slice();
      next[i]={name:name.value,seconds:seconds.valueAsNumber,q:current?.q??q};
      changeList(next,current?selected:i,!!current);
    });
    name.focus(); name.select();
  }
  function movePoint(i,j) {
    const next=points.slice();
    [next[i],next[j]]=[next[j],next[i]];
    changeList(next,next.indexOf(points[selected]),true);
  }
  function pointMenu(anchor,i) {
    const items=[["名称与时长",()=>editPoint(i)]];
    if(i>0) items.push(["向前移动",()=>movePoint(i,i-1)]);
    if(i+1<points.length) items.push(["向后移动",()=>movePoint(i,i+1)]);
    items.push(["删除点位",()=>dialog("删除点位？",["将删除「"+points[i].name+"」。"],"删除",()=>{
      const next=points.filter((_,j)=>i!==j);
      const keep=i!==selected||edited;
      changeList(next,keep?next.indexOf(points[selected]):Math.min(i,next.length-1),keep);
    },true),true]);
    dropdown(anchor,items);
  }
  $("listMenu").onclick=()=>dropdown($("listMenu"),[
    ["载入示例",()=>dialog("载入示例？",["这会替换当前序列和未保存的调节。"],"载入",()=>{
      changeList(examples,0); dirty=false; example=true;
      $("example").hidden=false;refresh();
    })],
    ["清空序列",()=>dialog("清空序列？",["将删除全部点位，保留屏幕中的姿态，方便从这里重新示教。"],"清空",()=>{
      changeList([],-1,true);dirty=false;refresh();
    },true),true]
  ]);
  $("add").onclick=()=>editPoint();
  $("update").onclick=()=>dialog("更新所选点位？",["用当前姿态替换「"+points[selected].name+"」，名称和时长保持不变。"],"更新",()=>{
    const next=points.slice();
    next[selected]={...points[selected],q};
    changeList(next,selected);
  });

  // Playback only changes the local preview. The sequence is immutable until
  // playback ends. Stop freezes an intermediate pose for further editing.
  function playbackControls() {
    document.querySelectorAll("#joints input,#points button,#import,#reset,#loop,#listMenu,#add").forEach(b=>{
      b.disabled=!!play;
    });
    $("stop").hidden=$("progress").hidden=!play;
    const label=!play?"播放预览":play.paused?"继续预览":"暂停预览";
    $("play").replaceChildren(icon(!play||play.paused?"play":"pause"),label);
    $("play").title=label;
  }
  function finish(done) {
    cancelAnimationFrame(play.frame);
    play=null; playbackControls();
    if(done) {selected=points.length-1;q=points[selected].q.slice();}
    edited=differs();
    renderPoints();
  }
  function tick(now) {
    if (!play||play.paused) return;
    const duration=total();
    play.elapsed+=Math.max(0,now-play.last)/1000;
    play.last=now;
    if(play.elapsed>=duration&&!loop) return finish(true);
    play.elapsed%=duration;
    let rest=play.elapsed, i=0;
    while(i<points.length-1&&rest>=points[i].seconds) rest-=points[i++].seconds;
    const a=points[i], b=points[i+1]??(loop?points[0]:a);
    if(selected!==i) {selected=i; highlight(i);}
    q=RSPoses.interpolate(a.q,b.q,Math.min(1,rest/a.seconds));
    $("time").textContent=play.elapsed.toFixed(1)+" / "+duration.toFixed(1)+" s";
    $("progress").firstChild.style.width=(play.elapsed/duration*100)+"%";
    refresh(true);
    play.frame=requestAnimationFrame(tick);
  }
  function pause() {
    cancelAnimationFrame(play.frame);play.paused=true;playbackControls();refresh();
  }
  $("loop").onclick=()=>{loop=!loop;pressed($("loop"),loop);rebuildPath();refresh();};
  $("stop").onclick=()=>finish(false);
  $("play").onclick=()=>{
    if(play&&!play.paused) return pause();
    discardDraft(()=>{
      if(!play) {
        hover=-1;edited=false;
        play={elapsed:0};
      }
      play.paused=false;
      playbackControls();
      play.last=performance.now();tick(play.last);
    });
  };
  document.addEventListener("visibilitychange",()=>{if(document.hidden&&play&&!play.paused) pause();});

  function chooseFile(kind) {
    const input=$("file");
    input.value="";
    input.onchange=async()=>{
      const file=input.files[0];
      if(!file) return;
      try {
        if(file.size>256*1024) throw new Error("文件超过 256 KiB，无法导入");
        const text=await file.text();
        if(play||modal.open) return notice("界面正在预览或编辑，请稍后重新导入");
        if(kind==="status") {
          const snapshot=RSPoses.fromStatus(text);
          dialog("读取姿态快照？",["仅显示文件中的历史读数，无法反映当前设备状态。将替换当前调节，已保存的点位保持不变。"],"载入预览",()=>{
            selected=-1;q=snapshot;edited=true;highlight(-1);refresh();
            notice("已载入历史姿态，点击「保存当前点位」可加入序列");
          });
        } else {
          const next=RSPoses.parse(text);
          dialog("导入 "+next.length+" 个点位？",["导入会替换当前序列和未保存的调节。"],"导入",()=>{
            changeList(next,next.length?0:-1);
            dirty=false;refresh();
          });
        }
      } catch(e) {notice("导入失败，"+e.message);}
    };
    input.click();
  }
  $("import").onclick=()=>dropdown($("import"),[
    ["导入点位文件",()=>chooseFile("points")],["读取姿态快照",()=>chooseFile("status")]
  ]);
  function download() {
    const file=new Blob([RSPoses.stringify(points)],{type:"application/json"});
    const link=el("a");
    link.href=URL.createObjectURL(file);
    link.download="b601-virtual-teach.json";
    link.click();
    setTimeout(()=>URL.revokeObjectURL(link.href),30000);
    dirty=false;refresh();notice("已请求下载虚拟点位文件，请确认文件已保存");
  }
  $("export").onclick=()=>{
    if(!edited) return download();
    dialog("仅导出已保存的点位？",["当前调节还没有保存。要一并导出，请取消并先保存或更新点位。"],"仅导出已有点位",download);
  };
  window.addEventListener("beforeunload",e=>{
    if(edited||dirty) {e.preventDefault();e.returnValue=true;}
  });
  units();renderPoints();
})();
