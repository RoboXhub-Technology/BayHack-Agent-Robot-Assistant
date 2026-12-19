"""Self-contained, read-only view of a B601-RS motor health recording."""
from base64 import b64encode
from hashlib import sha256
import json


def render_report(report: dict) -> str:
    """Keep telemetry in an inert data block. Only the fixed chart script may run."""
    data = json.dumps(report, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    digest = b64encode(sha256(_SCRIPT.encode()).digest()).decode()
    return (_PAGE.replace("@HASH@", digest) + '<script type="application/json" id="record">'
            + data + "</script>\n<script>" + _SCRIPT + "</script>\n</body></html>")


_PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'sha256-@HASH@'; style-src 'unsafe-inline'; connect-src 'none'; base-uri 'none'; form-action 'none'">
<title>B601-RS 电机健康报告 · BayHack</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f3f6f7;color:#132f3d;font:14px/1.5 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1220px;margin:auto;padding:24px}
header,.row,figcaption,.keys{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:8px}
h1,h2,p,figure{margin:0}h1{font-size:clamp(22px,3vw,30px);letter-spacing:.01em}h2{font-size:18px}
.brand{font-size:12px;color:#08645d;letter-spacing:.14em;font-weight:750}
.muted,small,footer{color:#516876;font-size:13px;overflow-wrap:anywhere}
#source{font-weight:700;background:#e2eef2;border-radius:6px;padding:5px 12px}
#source.sim{background:#ffdf92;color:#633500}
#status{background:#e2edf2;padding:12px 16px;border-left:4px solid #45708a;margin:15px 0;overflow-wrap:anywhere}
#status.alert{background:#ffebe8;color:#8f2019;border-color:#cc4639}
#status b{margin-right:12px}
#tabs{display:grid;grid-template-columns:repeat(7,1fr);gap:8px}
button,figure,.table{background:#fff;border:1px solid #d5e0e5;border-radius:10px}
button{font:inherit;color:inherit;cursor:pointer;text-align:left;padding:9px 14px;min-width:0}
button b{display:block;font-size:17px}
button:hover{border-color:#02776b}button[aria-pressed=true]{color:white;background:#075a55;border-color:#075a55}
button:focus-visible,input:focus-visible{outline:3px solid #ca7200;outline-offset:2px}
.row{margin:18px 0 10px}.keys{gap:16px}
.keys span:before{content:"";display:inline-block;width:17px;border-top:2px dashed #c23e34;vertical-align:middle;margin-right:5px}
.keys .limit:before{border-color:#b16b03}
#plots{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}
figure{position:relative;padding:11px 14px;font-weight:600;overflow:hidden}
figcaption b{font-size:19px;color:var(--ink)}
figcaption span:before{content:"";display:inline-block;width:14px;border-top:3px solid var(--ink);vertical-align:middle;margin-right:7px}
canvas{display:block;width:100%;height:145px;cursor:crosshair;touch-action:pan-y}
.cursor{position:absolute;height:106px;bottom:40px;border-left:1px dotted #354e5f;pointer-events:none}
#review{display:flex;align-items:center;gap:14px;margin-top:8px}
input{flex:1;min-width:0;accent-color:#075a55}output{font-weight:700;white-space:nowrap;min-width:92px;text-align:right}
#hint{color:#81520b;background:#fff2d6;padding:10px 14px;margin-top:12px;border-radius:6px}
.table{overflow:auto}table{border-collapse:collapse;white-space:nowrap;width:100%;font-size:13px;text-align:right}
th,td{padding:9px 12px;border-bottom:1px solid #e6ecef}
tr>*:first-child{text-align:left;position:sticky;left:0;background:#fff}
thead th{color:#526a78;font-weight:600}
tr.selected,tr.selected th{background:#e1f3ef;color:#075a55}
td.warn{font-weight:bold;color:#a43417}
#stillPanel tr>*:last-child{text-align:left;white-space:normal;min-width:14em;overflow-wrap:anywhere}
#criteria{margin:0 0 10px}
#windows tr.suspect,#windows tr.suspect th{background:#fff5e0}
#stillWindows tr.trigger,#stillWindows tr.trigger th,#windows tr.trigger,#windows tr.trigger th{background:#ffebe8;color:#8f2019}
footer{margin-top:12px}footer p{margin:6px 0}
@media(max-width:820px){main{padding:14px}#tabs{grid-template-columns:repeat(4,1fr)}button{padding:7px 9px}button b{font-size:15px}}
@media(max-width:660px){#plots{grid-template-columns:minmax(0,1fr)}.keys{gap:8px}#review label{display:none}figure{padding:10px}}
</style></head>
<body><main>
<header><div><div class="brand">BAYHACK &nbsp; / &nbsp; B601-RS</div>
<h1>电机健康报告</h1></div><b id="source"></b></header>
<p id="meta" class="muted"></p>
<noscript>需要在浏览器中启用 JavaScript 才能查看离线报告。</noscript>
<div id="status"><b id="state"></b><span id="reason"></span></div>
<div id="tabs" role="group" aria-label="选择电机，数值为温度峰值"></div>
<div class="row"><h2 id="selected"></h2>
<div class="keys muted"><span class="limit" id="threshold"></span><span id="event">首次触发时刻</span></div></div>
<div id="plots"></div>
<div id="review"><label for="time">移动指针或拖动时间轴查看同一时刻的读数</label>
<input type="range" min="0" step="1" id="time" aria-label="回放采样时间"><output id="clock" for="time"></output></div>
<p id="hint" hidden></p>
<section id="stillPanel" hidden aria-labelledby="stillTitle">
<div class="row"><h2 id="stillTitle"></h2><small>仅分析该轴在各时段内的反馈。静止分析不授权运动，也不会解除动作锁。</small></div>
<div class="table"><table>
<thead><tr>
<th>时段 s</th><th>判定</th><th>原始峰速<br>rad/s</th><th>滤波后峰速<br>rad/s</th><th>编码器峰速<br>rad/s</th>
<th>位置极差<br>rad</th><th>原始转矩极差<br>N·m</th><th>滤波转矩极差<br>N·m</th><th>判定依据</th>
</tr></thead><tbody id="stillWindows"></tbody>
</table></div>
<p class="muted">原始峰速取自状态帧。滤波后峰速取该速度的 100 毫秒滑动平均值的绝对峰值。编码器峰速由位置差和实际采样间隔估算，再经低通滤波后取绝对峰值。缺少记录时显示“—”。</p>
<p class="muted">滤波转矩极差取 100 毫秒滑动平均值的最大值与最小值之差。微动不代表安全。请区分原始换向统计与本次实际阻断原因。</p>
</section>
<div class="row"><h2 id="windowTitle"></h2><small id="windowNote"></small></div>
<p class="muted" id="criteria"></p>
<div class="table" id="windowTable" hidden><table>
<thead><tr>
<th>时段 s</th><th>帧数</th><th>超限帧 + / −</th><th>超限占比</th><th>换向次数</th>
<th>位置极差 rad</th><th>温度 °C</th><th>原始峰速 rad/s</th><th>峰值转矩 N·m</th><th>换向判定</th>
</tr></thead><tbody id="windows"></tbody>
</table></div>
<p class="muted">疑似振荡是 BayHack 对反馈数据的判断。电机故障位由驱动上报。速度换向也可能受反馈噪声影响，需结合现场异响和温升核查。</p>
<div class="row"><h2>七路全程统计</h2><small>电机选择栏显示峰温 · 表内转矩与速度为绝对峰值</small></div>
<div class="table"><table><thead><tr>
<th>电机</th><th>样本</th><th>末温 °C</th><th>峰温 °C</th><th>温升 °C</th><th>温度斜率 °C/min</th>
<th>转矩 N·m</th><th>速度 rad/s</th><th>位置极差 rad</th><th>频繁换向 / 低位移窗口</th>
</tr></thead><tbody id="summary"></tbody></table></div>
<footer>
<p>位置极差是全程最大值与最小值之差。稳定窗口内的速度频繁超限并换向可提示振荡，需结合现场情况复核。没有稳定窗口时无法判断。</p>
<p>曲线按约 10 Hz 展示，较长记录仅保留最后约 5 分钟。空白和长间断表示缺少数据。短时峰值请看全程统计表，温度斜率在采样满 5 秒后计算。</p>
<p>软件阻断温度仅供程序判断，不能作为持续运行的安全上限。</p>
<p><strong>离线记录不授权运动，也无法急停。</strong> 遇到发热、异响或故障，请保持人员隔离并按工位安全流程处理。</p>
</footer></main>
"""


_SCRIPT = r"""
"use strict";
const $ = id => document.getElementById(id);
const {motors, series, fault, stop_c, synthetic, channel, started_utc, duration_s,
       windows, last_hold, reversal_trace, strict_reversals=true, window_criteria:rules} = JSON.parse($("record").textContent);
const num = (v, digits=1) => Number.isFinite(v) ? v.toFixed(digits) : "—";
const nameOf = m => m.name === "gripper" ? "夹爪" : m.name.replace("joint","J");
const byTime = i => series[i].t;
const first = series.length ? byTime(0) : 0;
const eventAt = fault?.at_s;
// The fault time is when software processed the frame. Only the frozen
// trace identifies the exact CAN frame, even when other axes follow shortly.
const frozen = reversal_trace?.samples;
const traceEnd = frozen?.[frozen.length-1]?.[0];
const traceAxis = fault && motors.find(m=>m.name===reversal_trace?.name);
const trigger = traceAxis && Number.isFinite(traceEnd) && windows?.[traceAxis.name]?.find(w=>
    w.suspect && Number.isFinite(w.end_s) && Math.round(w.end_s*1e9)===Math.round(traceEnd*1e9));
const leftTime = Math.min(first, eventAt ?? first);
const rightTime = Math.max(leftTime+.1, duration_s ?? 0, eventAt ?? 0, series[series.length-1]?.t ?? 0);
const fraction = t => (t-leftTime)/(rightTime-leftTime);
const add = (parent, tag, text="") => {
    const node = document.createElement(tag);
    node.textContent = text;
    parent.append(node);
    return node;
};
$("source").textContent = synthetic ? "模拟演示 · 非实机数据" : "实机记录 · 离线回放";
$("source").classList.toggle("sim", synthetic);
$("meta").textContent = [channel, started_utc, "时长 "+num(duration_s,2)+" s"].join("   ·   ");
const deniedHold=motors.find(m=>last_hold?.[m.name]?.stillness && last_hold[m.name].stillness.status!=="stable");
$("status").classList.toggle("alert", !!fault || !!deniedHold);
$("state").textContent = fault ? "首次触发阻断条件 · "+(trigger ? nameOf(traceAxis)+" · " : "")+num(eventAt,3)+" s" :
    deniedHold ? nameOf(deniedHold)+" 未确认静止" :
    series.length ? "本次未记录阻断事件" : "没有曲线数据";
$("reason").textContent = fault?.reason ?? (deniedHold ? last_hold[deniedHold.name].stillness.reason :
    "仅供复核，不能排除未被记录的异常。");
$("threshold").textContent = "软件阻断参考 "+num(stop_c)+" °C";
$("event").hidden = !Number.isFinite(eventAt);
const tabs = motors.map((m,i)=>{
    const tab = add($("tabs"), "button", nameOf(m));
    add(tab, "b", num(m.max_c)+" °C");
    tab.addEventListener("click", ()=>select(i));
    const row = add($("summary"), "tr");
    add(row, "th", nameOf(m));
    const ratio = m.still_windows ? m.vibration_windows+" / "+m.still_windows : "—";
    [m.count, num(m.last_c), num(m.max_c), num(m.rise_c), num(m.slope_c_min,2),
     num(m.peak_nm,3), num(m.peak_rad_s,4), num(m.span_rad,6), ratio].forEach(v=>add(row, "td", v));
    if(m.vibration_windows) row.lastChild.className = "warn";
    return {tab,row};
});
const suspects = motors.filter(m=>m.vibration_windows);
if(suspects.length){
    $("hint").hidden = false;
    $("hint").textContent = suspects.map(nameOf).join("、")+" 均记录到低位移时原始速度频繁换向。"+
        (trigger ? "首次阻断由 "+nameOf(traceAxis)+" 触发。其余窗口仅供对照。" : "请结合静止分析与现场情况复核。");
}

// Show the recorded classification. Never infer it from decimated data or rounded display values.
const stillLabels=new Map([
    ["stable","窗口稳定"], ["micro_motion","疑似微动"], ["moving","疑似移动"],
    ["torque_change","转矩变化"], ["oscillation","疑似振荡"], ["insufficient","数据不足"]
]);
function showStillness(axis, rows){
    const hold=last_hold?.[axis.name];
    if(hold) rows=[hold,...rows];
    $("stillWindows").replaceChildren();
    $("stillPanel").hidden=!rows.some(w=>w.stillness);
    if($("stillPanel").hidden) return;
    $("stillTitle").textContent=nameOf(axis)+" 静止分析";
    for(const w of rows){
        const s=w.stillness;
        const row=add($("stillWindows"),"tr");
        if(w===trigger) row.className="trigger";
        add(row,"th",(w===hold ? "最近复检 " : w===trigger ? "首次阻断 " : "")+num(w.start_s,3)+" – "+num(w.end_s,3));
        const label=add(row,"td",s ? stillLabels.get(s.status) ?? "未知" : "未记录");
        if(s && s.status!=="stable") label.className="warn";
        [num(w.peak_rad_s,4), num(s?.filtered_peak_rad_s,4), num(s?.encoder_peak_rad_s,4),
         num(s?.span_rad,6), num(s?.torque_span_nm,3),
         num(s?.torque_shift_nm,3), s?.reason || "—"].forEach(value=>add(row,"td",value));
    }
}

function showWindows(axis){
    const rows=[...(windows?.[axis.name] ?? [])].reverse();
    showStillness(axis, rows);
    $("windowTitle").textContent=nameOf(axis)+" 逐帧统计";
    $("windowNote").textContent=rows.length ? "最近 "+rows.length+" 个完整窗口 · 从新到旧" : "";
    $("windows").replaceChildren();
    $("windowTable").hidden=!rows.length;
    if(!rows.length){
        $("criteria").textContent=windows ? "该轴没有完整的统计窗口。" :
            "此报告未保存逐帧统计。仅凭抽样曲线无法还原换向次数。";
        return;
    }
    $("criteria").textContent=rules ?
        "每个窗口至少 "+rules.min_duration_s+" s。绝对速度 > "+rules.speed_abs_gt_rad_s+" rad/s 的帧计为超限。"+
        "位置极差 ≤ "+rules.span_limit_rad[axis.name]+" rad、超限占比 ≥ "+
        num(100*rules.fast_fraction_min,0)+"% 且超限帧换向 ≥ "+rules.reversals_min+
        " 次，标为频繁换向。连续 "+rules.consecutive_min+" 个这样的窗口"+
        (strict_reversals ? "触发原始计数阻断。" : "触发位置、速度和转矩联合检查。") : "";
    for(const w of rows){
        const row=add($("windows"),"tr");
        add(row,"th",(w===trigger ? "首次阻断 " : "")+num(w.start_s,3)+" – "+num(w.end_s,3));
        [w.samples, w.fast_positive+" / "+w.fast_negative, num(100*w.fast_fraction)+"%", w.reversals,
         num(w.span_rad,6), num(w.min_c)+" – "+num(w.max_c), num(w.peak_rad_s,4), num(w.peak_nm,3)]
            .forEach(value=>add(row,"td",value));
        const result=add(row,"td",w.suspect ? "频繁换向 · 连续 "+w.consecutive_vibration :
            w.still ? "未命中" : "位移较大");
        if(w.suspect){row.className=w===trigger ? "trigger" : "suspect"; result.className="warn"}
    }
}

// Each motor uses the same horizontal time scale. Repaint only on resize or motor change.
const left = 78, right = 12, topY = 12, bottom = 118;
function draw({canvas,key,digits,ink}){
    const w=canvas.clientWidth, scale=Math.min(3,window.devicePixelRatio || 1);
    if(w<=left+right) return;
    canvas.width=w*scale;
    canvas.height=canvas.clientHeight*scale;
    const c=canvas.getContext("2d");
    c.scale(scale,scale);
    c.font="11px monospace";
    const x=t=>left+fraction(t)*(w-left-right);
    const line=(x1,y1,x2,y2,stroke)=>{
        c.strokeStyle=stroke;
        c.beginPath(); c.moveTo(x1,y1); c.lineTo(x2,y2); c.stroke();
    };
    const ticks=w>390 ? 4 : 2;
    c.fillStyle="#516876";
    for(let i=0;i<=ticks;i++){
        const t=leftTime+(rightTime-leftTime)*i/ticks;
        c.textAlign=i===ticks?"right":(i?"center":"left");
        c.fillText(num(t,rightTime-leftTime<1?2:1)+" s",x(t),139);
    }
    let low=Infinity,high=-Infinity;
    for(const p of series){
        const v=p[key][motor];
        if(Number.isFinite(v)){low=Math.min(low,v);high=Math.max(high,v)}
    }
    if(Number.isFinite(eventAt)){
        c.setLineDash([5,3]);
        line(x(eventAt),topY,x(eventAt),bottom,"#c23e34");
        c.setLineDash([]);
    }
    if(!Number.isFinite(low)){
        c.textAlign="center"; c.fillText("缺少反馈",w/2,68);
        return;
    }
    const pad=Math.max((high-low)*.08,10**(-digits));
    low-=pad; high+=pad;
    const y=v=>bottom-(v-low)/(high-low)*(bottom-topY);
    c.textAlign="right";
    for(const v of [low,(low+high)/2,high]){
        c.fillText(num(v,digits),left-8,y(v)+4);
        line(left,y(v),w-right,y(v),"#dfe7ea");
    }
    if(key==="c" && Number.isFinite(stop_c) && low<=stop_c && stop_c<=high){
        c.setLineDash([5,3]); line(left,y(stop_c),w-right,y(stop_c),"#b16b03"); c.setLineDash([]);
    }
    c.lineWidth=1.6;
    c.lineCap="round";
    c.strokeStyle=ink;
    c.beginPath();
    let previous=null;
    for(const p of series){
        const value=p[key][motor];
        if(!Number.isFinite(value)){previous=null; continue}
        const px=x(p.t), py=y(value);
        if(previous===null || p.t-previous>.30) c.moveTo(px,py);
        c.lineTo(px,py);
        previous=p.t;
    }
    c.stroke();
}

let motor=0;
const plots=[
    ["c","电机温度","°C",1,"#b3580b"],
    ["tau","转矩","N·m",3,"#6b4eb0"],
    ["v","速度","rad/s",4,"#205ab3"],
    ["q","位置","rad",6,"#00796a"]
].map(([key,title,unit,digits,ink])=>{
    const box=add($("plots"),"figure");
    box.style.setProperty("--ink",ink);
    const caption=add(box,"figcaption");
    add(caption,"span",title);
    const value=add(caption,"b");
    const canvas=add(box,"canvas");
    canvas.setAttribute("aria-label", title+"曲线，单位 "+unit);
    const cursor=add(box,"div");
    cursor.className="cursor";
    canvas.addEventListener("pointermove",e=>{
        if(!series.length) return;
        const f=(e.offsetX-left)/(canvas.clientWidth-left-right);
        const t=leftTime+f*(rightTime-leftTime);
        let a=0,b=series.length-1;
        while(a<b){
            const mid=(a+b)>>1;
            if(byTime(mid)<t) a=mid+1; else b=mid;
        }
        inspect(a>0 && t-byTime(a-1)<byTime(a)-t ? a-1 : a);
    });
    return {key,canvas,cursor,value,digits,unit,ink};
});
function inspect(i){
    $("time").value=i;
    const p=series[i];
    $("clock").textContent=p?num(p.t,3)+" s":"—";
    for(const {canvas,cursor,value,digits,unit,key} of plots){
        const v=p?.[key][motor];
        value.textContent=num(v,digits)+" "+unit;
        cursor.hidden=!Number.isFinite(v);
        if(p) cursor.style.left=(canvas.offsetLeft+left+fraction(p.t)*(canvas.clientWidth-left-right))+"px";
    }
}
function redraw(){
    plots.forEach(draw);
    inspect(Number($("time").value));
}
function select(i){
    motor=i;
    tabs.forEach(({tab,row},j)=>{
        tab.setAttribute("aria-pressed",i===j);
        row.classList.toggle("selected",i===j);
    });
    $("selected").textContent=nameOf(motors[i])+" 反馈曲线";
    showWindows(motors[i]);
    redraw();
}
$("time").disabled=!series.length;
$("time").max=Math.max(0,series.length-1);
$("time").value=$("time").max;
$("time").addEventListener("input",e=>inspect(Number(e.target.value)));
window.addEventListener("resize",redraw);
const flagged=motors.find((m,i)=>fault?.reason?.includes(m.name) ||
    fault?.reason?.includes("电机 "+(i+1)+" "));
const hottest=motors.reduce((a,b)=>(b.max_c??-Infinity)>(a.max_c??-Infinity)?b:a);
select(motors.indexOf((trigger && traceAxis) || flagged || deniedHold || suspects[0] || hottest));
"""
