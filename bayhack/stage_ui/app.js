(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const {plan, replay, camera, colorOnly, desk} = JSON.parse($("config").textContent);
  const {Round, radius} = StageGame;
  const canvas = $("palm"), scene = RSScene.create($("arm"), ()=>{});
  scene.zoom(1.13);
  const total = plan.length;
  const poses = plan.map(p=>RSKinematics.fk(p.q));
  const mix = (a,b,f) => a.map((v,j)=>v+(b[j]-v)*f);
  const ease = x => (3-2*x)*x*x;
  const pad = x => String(x).padStart(2,"0");
  const mm = n => Number.isFinite(n) ? Math.round(n)+" mm" : "—";
  const xy = pair => pair ? pair.slice(0,2).map(v=>Math.round(v*100)).join(", ")+" %" : "—";
  const text = (id,str) => { if ($(id).textContent!==str) $(id).textContent = str; };
  const bones = [[0,.165],[-.059,.110],[-.10,.066],[-.144,.025],[-.176,-.04],
    [-.07,-.04],[-.083,-.124],[-.09,-.18],[-.091,-.225],[-.018,-.054],[-.02,-.149],
    [-.018,-.215],[-.016,-.257],[.037,-.046],[.049,-.129],[.055,-.192],[.058,-.226],
    [.081,-.025],[.103,-.081],[.117,-.129],[.125,-.158]];
  const phases = desk ? ["测量空桌",...Array.from({length:desk.count},(_,i)=>"掌心 "+(i+1)),
                          "手腕起点","自主抬腕"] : plan.map(p=>p.name);
  const steps = phases.map(label=>{
    const dot = document.createElement("span");
    dot.title = label;
    return $("steps").appendChild(dot);
  });
  const modes = {
    auto:["掌心接力","掌心在圆内停留，虚拟机械臂切换到下一个点位。","模拟手掌","AUTO"],
    pointer:["掌心接力","移动鼠标或按住触屏，将掌心带入圆内并稍作停留。","手动体验","POINTER"],
    live:["掌心接力","在相机前举起一只手，掌心移到圆内并保持片刻。",
      colorOnly?"彩色实拍 · 二维":"相机实拍",colorOnly?"RGB":"RGB-D"],
    replay:["双指尖标定回放","24 个仿真姿态，前 18 个拟合，后 6 个独立验证。","指尖跟踪","SIM  /  640 × 480"]
  };
  const tabs = [...document.querySelectorAll("nav button")];
  const home = [.32,.58];
  let collecting=false, deskState=desk, resultSvg=null, resultImage=null;
  let mode, round, elapsed, since, index, doneAt, prior, pointer, paused, depth = false;
  let generation = 0;
  const live = new StagePreview();
  let trail = [], aspect = 4/3;
  let lastPose = null, lastCount = -1;
  function size() {
    const w = Math.min($("view").clientWidth,$("view").clientHeight*aspect);
    canvas.style.width = w+"px";
    canvas.style.height = w/aspect+"px";
  }
  new ResizeObserver(size).observe($("view"));
  function discardFrame() {
    generation++;
    live.reset();
    trail = [];
    round.clear();
  }
  document.addEventListener("visibilitychange",()=>{if (mode==="live") discardFrame();});
  function reset(next) {
    mode = next;
    paused = false;
    if (mode!=="live") depth = false;
    round = new Round(total, depth);
    trail = [];
    pointer = home;
    prior = home;
    elapsed = since = index = 0;
    doneAt = null;
    discardFrame();
    lastPose = null;
    lastCount = -1;
    if (mode!=="live") aspect = 4/3;
    size();
    $("signal").hidden = true;
    for (const button of tabs) button.setAttribute("aria-pressed",button.dataset.mode===mode);
    canvas.classList.toggle("manual",mode==="pointer");
    ["title","subtitle","source","modeTag"].forEach((id,i)=>text(id,modes[mode][i]));
    const replaying = mode==="replay";
    const labels = replaying ? ["样本分组","指尖中点深度","残差"] :
      mode==="live" && !colorOnly ? ["掌心位置","掌心深度","手腕深度"] : ["掌心位置","手腕位置","停留进度"];
    labels.forEach((v,i)=>text("m"+(i+1),v));
    $("save").hidden = replaying;
    $("save").disabled = true;
    $("depth").hidden = mode!=="live" || colorOnly;
    $("depth").setAttribute("aria-pressed",String(depth));
    text("depth",depth ? "深度 ±40 mm" : "二维模式");
    text("countLabel",replaying ? "仿真采样" : "已命中");
    text("pause","暂停");
    text("note",camera ? "仅虚拟机械臂 · 退出时请在终端按 Ctrl+C 释放相机" :
      replaying ? "仿真误差仅用于算法演示 · 不代表真机精度" : "机械臂全程仿真 · 未连接真机");
  }
  for (const button of tabs) {
    if (button.dataset.mode==="live") button.hidden = !camera;
    button.onclick = ()=>reset(button.dataset.mode);
  }
  $("reset").onclick = ()=>reset(mode);
  $("pause").onclick = ()=>{
    paused = !paused;
    discardFrame();
    text("pause",paused?"继续":"暂停");
    if (paused) text("hint","演示已暂停");
    if (mode==="live") {
      text("signal","已暂停 · 不计分");
      $("signal").hidden = !paused;
    }
  };
  $("depth").onclick = ()=>{ depth=!depth; reset("live"); };
  $("depth").title = "切换二维与深度判定，重新开始本轮";
  $("center").onclick = ()=>{scene.setView("iso");scene.zoom(1.13);};
  $("full").onclick = async ()=>{
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await document.documentElement.requestFullscreen();
    } catch { text("full","请按 F11"); }
  };
  function download(blob,name) {
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href=url;
    a.download=name;
    a.click();
    setTimeout(()=>URL.revokeObjectURL(url),2000);
  }
  $("save").onclick = ()=>{
    if (desk) {
      if (resultSvg) download(new Blob([resultSvg],{type:"image/svg+xml;charset=utf-8"}),"bayhack-desk.svg");
      return;
    }
    const records = round.samples.map((s,i)=>({...s,point:plan[i].name,
      ms:s.ms-round.samples[0].ms}));
    const data = {format:"bayhack.palm-hits.v1",input:mode,synthetic:mode!=="live",virtual_arm:true,
      calibration:false,units:"normalized xy, optical z in mm, ms since first hit",
      reference_z_mm:round.reference, depth_tolerance_mm:depth ? 40 : null, records};
    download(new Blob([JSON.stringify(data,null,2)],{type:"application/json"}),"bayhack-"+mode+"-hits.json");
  };
  function move(e) {
    if (mode!=="pointer") return;
    const rect=canvas.getBoundingClientRect();
    pointer=[(e.clientX-rect.left)/rect.width,(e.clientY-rect.top)/rect.height];
  }
  canvas.onpointermove=move;
  canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId); move(e);};
  canvas.onpointerleave=canvas.onpointercancel=()=>{pointer=null;};

  // Poll only the latest local image. Repeated frames never accrue dwell time.
  async function poll() {
    let interval = 100;
    if (mode==="live" && !paused && !document.hidden) {
      interval = 14;
      const request = generation;
      const controller = new AbortController();
      const timer = setTimeout(()=>controller.abort(),1200);
      try {
        const start = performance.now();
        const headers = {"X-Last-Frame":String(live.lastId)};
        if (desk) headers["X-Desk-Sample"] = collecting ? "1" : "0";
        const response = await fetch("frame",{cache:"no-store",signal:controller.signal,headers});
        if (!response.ok) throw new Error();
        if (response.status===200) {
          const packet = await response.json();
          const image = new Image();
          image.src="data:image/jpeg;base64,"+packet.jpg;
          await image.decode();
          if (generation===request) {
            const now = performance.now();
            live.push(packet,image,start,now,Number(response.headers.get("X-Preview-Ms")));
            interval = Math.max(0,16-(now-start));
          }
        }
      } catch {
        if (generation===request) {
          live.error();
          round.clear();
          interval=100;
        }
      } finally {clearTimeout(timer);}
    }
    setTimeout(poll,interval);
  }

  function showArm(f) {
    const pose = !index || f===1 ? poses[index] :
      RSKinematics.fk(mix(plan[index-1].q,plan[index].q,f));
    if (lastPose!==pose) {
      scene.update(pose,{sweep:poses,playing:true,moving:true});
      lastPose=pose;
      text("tcp",pose.tcp.map(v=>Math.round(v)).join("  "));
      text("pose",plan[index].name);
    }
    text("motion",f<1 ? "换姿中" : "已到位");
  }
  function showCount(count) {
    if (lastCount===count) return;
    lastCount=count;
    text("count",pad(count));
    steps.forEach((dot,i)=>{dot.className=i<count?"done":i===count?"active":"";});
    $("save").disabled=desk ? !resultSvg : !count;
  }
  function deskLabels(labels) {
    ["pose","tcp","motion"].forEach((id,i)=>{$(id).previousElementSibling.textContent=labels[i];});
  }
  function setupDesk() {
    document.body.classList.add("desk");
    document.title="BayHack · 桌面采样";
    for (const id of ["arm","save","center","reset","depth"]) $(id).hidden=true;
    $("deskPlot").hidden=false;
    text("title","掌心定位与自主抬腕");
    text("subtitle","在机械臂工作区外体验 · 仅用相机测量，虚拟夹爪不会驱动设备。");
    text("rightTitle","桌面高度 · 侧视示意");
    $("note").previousElementSibling.textContent="BayHack  /  RGB-D";
    text("source","手部实拍");
    text("pause","采空桌 (S)");
    text("countLabel","已完成");
    text("total",String(phases.length));
    $("steps").style.gridTemplateColumns="repeat("+phases.length+",1fr)";
    ["掌心位置","掌心深度","腕部深度"].forEach((label,i)=>text("m"+(i+1),label));
    deskLabels(["掌心离桌","手腕离桌","抬升量"]);
    text("note","自动保存至 "+desk.file+" · 终端 Ctrl+C 退出");
    $("pause").onclick=()=>{
      collecting=!collecting;
      text("pause",collecting?"暂停采样":"继续采样 (S)");
    };
    document.addEventListener("keydown",ev=>{
      if (ev.key.toLowerCase()==="s" && !ev.repeat && !ev.ctrlKey && !ev.metaKey) $("pause").click();
    });
  }
  function drawDesk(preview, hint) {
    if (preview.desk) deskState=preview.desk;
    const s=deskState, done=s.phase==="done";
    const fresh=done || !!(collecting && preview.measured);
    if (done && !resultSvg && s.result) {
      resultSvg=deskResultSvg(s.result);
      if (resultSvg) {
        resultImage=new Image();
        resultImage.src="data:image/svg+xml;charset=utf-8,"+encodeURIComponent(resultSvg);
        $("save").hidden=$("save").disabled=false;
        $("save").title="导出本轮 SVG 成绩图，不含相机影像";
        text("save","导出成绩图");
        deskLabels(["起点腕高","终点腕高","横向偏移"]);
        const values=[s.result.baseline_mm,s.result.wrist_mm,s.result.lateral_mm];
        ["pose","tcp","motion"].forEach((id,i)=>text(id,Number.isFinite(values[i])?values[i].toFixed(1)+" mm":"—"));
        $("deskPlot").setAttribute("aria-label","自主抬腕曲线，实测 "+mm(s.result.raised_mm)+
          "，目标 "+s.result.target_mm+" ± "+s.result.tolerance_mm+" mm，掌心命中 "+s.result.count+" 个");
      }
    }
    const visual={...s,fresh,collecting,resultImage};
    const overlay=preview.overlay;
    const active=fresh && s.phase==="palm";
    paintPalm(canvas,{...overlay,image:preview.image,opacity:preview.opacity??1,virtual:false,
      radius:s.radius,target:active?s.target:null,progress:s.progress,hit:active && s.progress>0,
      completed:false,time:elapsed/1000});
    if (preview.state==="live" && !done && (s.phase==="table" || fresh)) deskOverlay(canvas,visual);
    paintDesk($("deskPlot"),visual);
    text("v1",xy(overlay?.palm));
    text("v2",mm(overlay?.palm?.[2]));
    text("v3",mm(overlay?.wrist?.[2]));
    if (!resultSvg) {
      text("pose",fresh?mm(s.palm_mm):"—");
      text("tcp",fresh?mm(s.wrist_mm):"—");
      text("motion",fresh && s.baseline_mm!=null && s.wrist_mm!=null?mm(s.wrist_mm-s.baseline_mm):"—");
    }
    const count=s.phase==="table"?0:1+s.index+Number(s.baseline_mm!=null)+Number(done);
    showCount(count);
    if (done) {
      collecting=false;
      $("pause").disabled=true;
      text("pause","已保存");
      text("rightTitle",resultImage?.naturalWidth?"本轮实测 · 抬腕曲线":"最终样本 · 侧视示意");
      text("hint",s.hint);
    } else {
      const idle=s.phase==="table"?"清空方框内的桌面，按 S 或点击「采空桌」。":"已暂停，按 S 继续采样。";
      text("hint",hint || (!collecting?idle:fresh?s.hint:"等待下一组手部识别结果。"));
    }
  }
  function playback(age, f) {
    const {samples,fit_count,p95_mm}=replay;
    const row=samples[index], validation=index>=fit_count;
    paintReplay(canvas,{samples,index,progress:f,time:elapsed/1000});
    text("v1",validation?"独立验证":"拟合");
    text("v2",f===1?mm(row.z):"—");
    text("v3",f===1?row.error.toFixed(2)+" mm":"—");
    const count=index+Number(age>=1050);
    showCount(count);
    text("hint",count===total?"仿真完成 · 独立验证 P95 "+p95_mm.toFixed(2)+" mm · 即将重播":
      (validation?"独立验证":"拟合采样")+" · 仿真点位 "+pad(index+1)+" / 24");
    if (age>=1580 && index<total-1) {index++; since=elapsed;}
    else if (age>=5400) reset(mode);
  }
  function interaction(now,age,f) {
    let palm=null, wrist=null, points=null, image=null, opacity=1, fresh=true, hint;
    let observation=null;
    if (mode==="live") {
      const preview=live.read(now);
      image=preview.image;
      if (image && aspect!==image.naturalWidth/image.naturalHeight) {
        aspect=image.naturalWidth/image.naturalHeight;
        size();
      }
      observation=preview.raw;
      fresh=!!observation;
      $("signal").hidden = preview.state==="live";
      if (preview.state==="live") {
        text("modeTag",preview.rate || modes.live[3]);
        if (preview.overlay) ({palm,wrist,points}=preview.overlay);
        else round.clear();
      } else {
        round.clear();
        opacity=preview.opacity ?? 1;
        const held=preview.state==="hold", lost=preview.state==="lost";
        text("modeTag",modes.live[3]);
        text("signal",held?"画面暂留 · 不计分":lost?"画面中断 · 不计分":"正在连接相机");
        hint=lost?"等待相机恢复，请检查终端。":"等待相机新帧，恢复后自动继续。";
      }
      if (desk) return drawDesk(preview,hint);
    } else {
      palm=mode==="pointer"?pointer:mix(prior,round.target,ease(Math.min(1,age/1620)));
      if (palm) {
        points=bones.map(([x,y])=>[palm[0]+x/aspect,palm[1]+y]);
        wrist=points[0];
      }
    }
    if (fresh && palm) {
      trail.push(palm);
      if (trail.length>25) trail.shift();
    } else if (!palm) trail=[];
    // Smoothed coordinates are for the overlay only. Dwell and export use the original measurement.
    const hit = fresh && f===1 && (mode==="live" ?
      round.observe(observation.hand_ms,observation.palm,observation.wrist,aspect) :
      round.observe(elapsed,palm,wrist,aspect));
    if (hit && round.completed) doneAt=elapsed;
    if (hit && !round.completed) {
      prior=palm;
      index++;
      since=elapsed;
    }
    const done=round.completed;
    paintPalm(canvas,{image,opacity,points,palm,wrist,target:mode==="live" && hint?null:round.target,radius,progress:round.progress,
      hit:round.hit,completed:done,virtual:mode!=="live",trail,time:elapsed/1000});
    text("v1",xy(palm));
    const showDepth=mode==="live" && !colorOnly;
    text("v2",showDepth?mm(palm?.[2]):xy(wrist));
    text("v3",showDepth?mm(wrist?.[2]):Math.round((done?1:round.progress)*100)+" %");
    if (done && !hint) hint=mode==="auto"?"24 个目标全部命中 · 即将重播":"本轮完成，可导出命中数据或重来。";
    else if (!hint && !palm) hint=mode==="live"?"请将一只完整的手放入画面。":"请将指针移入左侧画面。";
    else if (palm && depth && !Number.isFinite(palm[2])) hint="掌心深度无效，请调整距离或切换到二维模式。";
    else if (palm && depth && round.reference!==null && Math.abs(palm[2]-round.reference)>40) {
      hint=(palm[2]>round.reference?"靠近相机":"远离相机")+" · 参考深度 "+mm(round.reference)+" ±40 mm";
    }
    if (!hint) hint=round.hit?"保持掌心不动…":f<1?"虚拟机械臂正在换姿":"将掌心移入金色圆环";
    if (depth && round.reference!==null && !hint.includes("深度")) hint+=" · Z "+mm(round.reference)+" ±40 mm";
    text("hint",hint);
    showCount(round.samples.length);
    if (mode==="auto" && done && elapsed-doneAt>3200) reset(mode);
  }
  let previous=0;
  function draw(now) {
    requestAnimationFrame(draw);
    const dt=now-previous;
    if (dt<30) return;
    previous=now;
    if (paused || document.hidden) return;
    elapsed+=Math.min(100,dt);
    const age=elapsed-since;
    const progress=index===0?1:ease(Math.min(1,age/800));
    if (!desk) showArm(progress);
    if (mode==="replay") playback(age,progress);
    else interaction(performance.now(),age,progress);
  }
  reset(camera?"live":"auto");
  if (desk) setupDesk();
  if (camera) poll();
  requestAnimationFrame(draw);
})();
