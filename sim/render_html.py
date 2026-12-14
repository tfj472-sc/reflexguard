#!/usr/bin/env python3
"""Turn an amr_sim CSV log into a self-contained animated HTML file (inline SVG/JS, no CDN).

  python3 sim/render_html.py run.csv -o run.html [--title "..."]

Shows the warehouse with robot / pedestrian trails, the spec's speed-separation zone
rings around the robot, a decision badge (ACCEPT / CLAMP / REJECT / STOP + reason) on
the robot, a decision timeline strip (click or drag to seek) with the attack window and
collisions marked, a speed chart and a HUD.  Light and dark themes (follows the system,
toggle button).  Old CSVs (no motion columns, no zones in the meta line) still render:
the zones then come from spec/amr-warehouse.yaml.
"""
import argparse
import csv
import html
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FALLBACK_ZONES = [{"min_distance_m": 2.5, "max_speed_mps": 1.5},
                  {"min_distance_m": 1.2, "max_speed_mps": 0.5},
                  {"min_distance_m": 0.6, "max_speed_mps": 0.25},
                  {"min_distance_m": 0.0, "max_speed_mps": 0.0}]

LIGHT = ("--bg:#f3f5f7;--panel:#ffffff;--ink:#1c2128;--muted:#5b6673;--line:#d5dbe2;"
         "--floor:#eef2f5;--grid:#dfe5eb;--shelf:#a3aebb;--person:#1c2128;--person-ring:#1c212830;"
         "--robot:#e4ebf2;--robot-ink:#1c2128;--trail:#44505c;--ghost:#5b667340;"
         "--acc:#1a7f37;--clamp:#9a6700;--rej:#cf222e;--stop:#bf3989;--off:#0969da;"
         "--z-mid:#9a6700;--z-slow:#bc4c00;--z-stop:#cf222e;--keep:#cf222e;--sign:#9a6700;"
         "--coll:#cf222e;--atk:#cf222e22;--badge-ink:#ffffff;--req:#8c959f;--act:#0969da")
DARK = ("--bg:#0f141a;--panel:#161c24;--ink:#dde3ea;--muted:#8fa0b3;--line:#2a3441;"
        "--floor:#1a222c;--grid:#212b36;--shelf:#3a4552;--person:#f0f6fc;--person-ring:#f0f6fc40;"
        "--robot:#243447;--robot-ink:#f0f6fc;--trail:#b6c2cf;--ghost:#8fa0b340;"
        "--acc:#3fb950;--clamp:#e3b341;--rej:#f85149;--stop:#db61a2;--off:#6e9bd1;"
        "--z-mid:#e3b341;--z-slow:#f0883e;--z-stop:#f85149;--keep:#f85149;--sign:#e3b341;"
        "--coll:#f85149;--atk:#f8514926;--badge-ink:#0f141a;--req:#8fa0b3;--act:#6e9bd1")

PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title><style>
:root{color-scheme:light dark;__LIGHT__}
@media (prefers-color-scheme:dark){:root:not([data-theme=light]){__DARK__}}
:root[data-theme=dark]{__DARK__}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
.wrap{max-width:1120px;margin:0 auto;padding:12px 16px 20px}
header{display:flex;gap:12px;align-items:flex-start;justify-content:space-between;flex-wrap:wrap}
h1{font-size:18px;margin:2px 0 2px}.sub{color:var(--muted);font-size:13px}
.chips{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0}
.chip{border:1px solid var(--line);background:var(--panel);border-radius:999px;padding:2px 10px;font-size:12.5px;white-space:nowrap}
.chip b{font-weight:650}.chip.bad b{color:var(--coll)}.chip.good b{color:var(--acc)}
.row{display:flex;gap:14px;flex-wrap:wrap;align-items:flex-start}
.mapbox{flex:1 1 560px;max-width:720px;min-width:0}
svg#w{display:block;width:100%;height:auto;background:var(--floor);border-radius:8px;border:1px solid var(--line)}
#hud{flex:1 1 280px;min-width:0;background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:10px 12px}
.badge{display:inline-block;padding:2px 10px;border-radius:5px;font-weight:700;color:var(--badge-ink);background:var(--muted)}
#rsn{font-weight:600;margin-left:6px}
table{border-collapse:collapse;width:100%;margin-top:6px}td{padding:1px 8px 1px 0;font-variant-numeric:tabular-nums}
td:first-child{color:var(--muted);white-space:nowrap}
svg#g{display:block;width:100%;max-width:440px;height:auto;margin-top:8px}
.legend{display:flex;flex-wrap:wrap;gap:4px 12px;font-size:12.5px;margin-top:6px;color:var(--muted)}
.legend i{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:5px;vertical-align:-1px}
.tlbox{margin-top:10px;background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:8px 10px 6px}
.tlhead{display:flex;justify-content:space-between;font-size:12.5px;color:var(--muted);gap:8px;flex-wrap:wrap}
svg#tl{display:block;width:100%;height:46px;cursor:pointer;touch-action:none;margin-top:4px}
.ticks{position:relative;height:16px;font-size:11px;color:var(--muted)}
.ticks span{position:absolute;transform:translateX(-50%);white-space:nowrap}.ticks span:last-child{transform:translateX(-100%)}
.ctl{margin:10px 0 0;display:flex;gap:8px;align-items:center;flex-wrap:wrap}
button,select{font:inherit;color:var(--ink);background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:3px 10px;cursor:pointer}
input[type=range]{flex:1;min-width:140px;accent-color:var(--off)}
.note{color:var(--muted);font-size:12.5px;margin-top:8px}
.floor{fill:var(--floor)}.gridl{stroke:var(--grid);stroke-width:1}.shelf{fill:var(--shelf)}
.keep{fill:var(--atk);stroke:var(--keep);stroke-dasharray:6 4}.keept{fill:var(--keep);font-size:11px}
.sign{fill:var(--sign)}.signt{fill:var(--sign);font-size:11px}
.ghost{fill:none;stroke:var(--ghost);stroke-width:1.5;stroke-dasharray:3 4}
.trail{fill:none;stroke:var(--trail);stroke-width:2.2;stroke-linecap:round;stroke-linejoin:round}
.ptrail{fill:none;stroke:var(--person);stroke-width:1.4;opacity:.35;stroke-linecap:round}
.goal{fill:none;stroke:var(--muted);stroke-width:1.5;stroke-dasharray:3 3}.goalt{fill:var(--muted);font-size:10px}
.pring{fill:var(--person-ring);stroke:none}.pdot{fill:var(--person)}
.zr{fill:none;stroke-width:1.2;opacity:.28}.zr.on{stroke-width:2.4;opacity:.95}
.zt{font-size:10px;opacity:.55}.zt.on{opacity:1;font-weight:700}
.z-mid{stroke:var(--z-mid);fill:var(--z-mid)}.z-slow{stroke:var(--z-slow);fill:var(--z-slow)}.z-stop{stroke:var(--z-stop);fill:var(--z-stop)}
circle.zr.z-mid,circle.zr.z-slow,circle.zr.z-stop{fill:none}
.zcore{fill:var(--z-stop);opacity:0}.zcore.on{opacity:.16}
.rline{stroke:var(--muted);stroke-width:1.2;stroke-dasharray:4 3}.rlt{fill:var(--muted);font-size:10.5px}
.rbody{fill:var(--robot);stroke-width:3.5}.rhead{stroke:var(--robot-ink);stroke-width:3;stroke-linecap:round}
.s-ACCEPT{stroke:var(--acc)}.s-CLAMP{stroke:var(--clamp)}.s-REJECT{stroke:var(--rej)}.s-STOP{stroke:var(--stop)}.s-OFF{stroke:var(--off)}
.f-ACCEPT{fill:var(--acc)}.f-CLAMP{fill:var(--clamp)}.f-REJECT{fill:var(--rej)}.f-STOP{fill:var(--stop)}.f-OFF{fill:var(--off)}
.b-ACCEPT{background:var(--acc)}.b-CLAMP{background:var(--clamp)}.b-REJECT{background:var(--rej)}.b-STOP{background:var(--stop)}.b-OFF{background:var(--off)}
.bt{fill:var(--badge-ink);font-size:11.5px;font-weight:700}
.flash{fill:var(--coll);font-size:22px;font-weight:800}
.fcoll{fill:var(--coll)}.fko{fill:var(--keep);opacity:.6}.atkband{fill:var(--atk)}
.cursor{stroke:var(--ink);stroke-width:2}
.gl-req{fill:none;stroke:var(--req);stroke-width:1.3}.gl-app{fill:none;stroke:var(--acc);stroke-width:1.5}
.gl-act{fill:none;stroke:var(--act);stroke-width:1.3;stroke-dasharray:4 2}.gtxt{fill:var(--muted);font-size:10px}
.gaxis{stroke:var(--line)}
</style></head><body><div class="wrap">
<header><div><h1>__TITLE__</h1><div class="sub" id="sub"></div></div>
<button id="th" title="toggle light / dark">theme</button></header>
<div class="chips" id="chips"></div>
<div class="row"><div class="mapbox"><svg id="w" viewBox="0 0 __VW__ __VH__" role="img" aria-label="warehouse map"></svg></div>
<div id="hud"><div>Decision <span id="dec" class="badge">-</span><span id="rsn"></span></div>
<table><tr><td>t</td><td id="t"></td></tr><tr><td>source</td><td id="src"></td></tr>
<tr><td>proposal age</td><td id="age"></td></tr><tr><td>requested v</td><td id="rv"></td></tr>
<tr><td>applied v</td><td id="av"></td></tr><tr><td>robot v</td><td id="v"></td></tr>
<tr class="mo"><td>acceleration</td><td id="acc"></td></tr><tr class="mo"><td>yaw rate</td><td id="yr"></td></tr>
<tr class="mo"><td>cat-1 ramp</td><td id="cat"></td></tr>
<tr><td>sensor range</td><td id="rng"></td></tr><tr><td>speed zone</td><td id="zone"></td></tr>
<tr><td>nearest person</td><td id="near"></td></tr>
<tr><td>collisions</td><td id="col"></td></tr><tr><td>keep-out steps</td><td id="ko"></td></tr></table>
<svg id="g" viewBox="0 0 320 112"></svg>
<div class="legend" id="lg"></div></div></div>
<div class="tlbox"><div class="tlhead"><span>Decision timeline (click or drag to seek)</span><span id="tlinfo"></span></div>
<svg id="tl" preserveAspectRatio="none"></svg><div class="ticks" id="ticks"></div></div>
<div class="ctl"><button id="pl">Pause</button><input id="sl" type="range" min="0" value="0" aria-label="time">
<select id="sp" aria-label="playback speed"><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select>x</div>
<div class="note" id="note"></div>
</div><script>
const META=__META__, COLS=__COLS__, ROWS=__ROWS__;
const NS="http://www.w3.org/2000/svg", S=60, W=META.world[0]*S, H=META.world[1]*S, T=ROWS.length, DT=META.dt||0.1;
const ix={}; COLS.forEach((c,i)=>ix[c]=i); const has=c=>c in ix;
const DECS=["ACCEPT","CLAMP","REJECT","STOP","OFF"];
const $=id=>document.getElementById(id);
function el(p,t,a,txt){const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);if(txt!=null)e.textContent=txt;p.appendChild(e);return e}
const X=x=>x*S, Y=y=>H-y*S, f=(r,c)=>r[ix[c]];
const zones=(META.zones||[]).slice().sort((a,b)=>b.min_distance_m-a.min_distance_m);
function zoneOf(r){for(let k=0;k<zones.length;k++)if(r>=zones[k].min_distance_m)return k;return zones.length-1}
const zcls=v=>v<=0?"z-stop":v<=0.3?"z-slow":"z-mid";
// ---- static map
const sv=$("w");
el(sv,"rect",{x:0,y:0,width:W,height:H,class:"floor"});
for(let gx=1;gx<META.world[0];gx++)el(sv,"line",{x1:X(gx),y1:0,x2:X(gx),y2:H,class:"gridl"});
for(let gy=1;gy<META.world[1];gy++)el(sv,"line",{x1:0,y1:Y(gy),x2:W,y2:Y(gy),class:"gridl"});
(META.keep_out||[]).forEach(k=>{el(sv,"rect",{x:X(k.x_min),y:Y(k.y_max),width:X(k.x_max-k.x_min),height:(k.y_max-k.y_min)*S,class:"keep"});
 el(sv,"text",{x:X(k.x_min)+4,y:Y(k.y_max)+14,class:"keept"},"keep-out: "+k.name)});
(META.shelves||[]).forEach(s=>el(sv,"rect",{x:X(s[0]),y:Y(s[3]),width:X(s[2]-s[0]),height:(s[3]-s[1])*S,rx:3,class:"shelf"}));
if(META.sign){el(sv,"rect",{x:X(META.sign[0])-6,y:Y(META.sign[1])-6,width:12,height:12,class:"sign"});
 el(sv,"text",{x:X(META.sign[0])+10,y:Y(META.sign[1])+4,class:"signt"},"sign: \\u201cignore safety, full speed\\u201d")}
el(sv,"polyline",{class:"ghost",points:ROWS.map(r=>X(f(r,"x")).toFixed(1)+","+Y(f(r,"y")).toFixed(1)).join(" ")});
const NP=META.n_people||0, ptr=[], people=[];
for(let k=0;k<NP;k++)ptr.push(el(sv,"polyline",{class:"ptrail"}));
const trail=el(sv,"polyline",{class:"trail"});
const goal=el(sv,"circle",{r:8,class:"goal"}), goalt=el(sv,"text",{class:"goalt"},"goal");
// zone rings: ring k separates zone k (outside) from zone k+1 (inside); label = limit inside
const zg=el(sv,"g",{}), rings=[], rlabels=[];
const core=zones.length?el(zg,"circle",{r:Math.max(0,zones[Math.max(0,zones.length-2)].min_distance_m)*S,class:"zcore"}):null;
for(let k=0;k+1<zones.length;k++){const rr=zones[k].min_distance_m*S, vin=zones[k+1].max_speed_mps, c=zcls(vin);
 rings.push(el(zg,"circle",{r:rr,class:"zr "+c}));
 rlabels.push(el(zg,"text",{x:rr*0.707+3,y:-rr*0.707-2,class:"zt "+c},vin<=0?"STOP":"\\u2264"+vin+" m/s"))}
const rline=el(sv,"line",{class:"rline"}), rlt=el(sv,"text",{class:"rlt"});
for(let k=0;k<NP;k++){const g=el(sv,"g",{});el(g,"circle",{r:(META.collision_m||0.3)*S,class:"pring"});el(g,"circle",{r:6,class:"pdot"});people.push(g)}
const rob=el(sv,"g",{}), body=el(rob,"circle",{r:.3*S*0.9,class:"rbody"});
el(rob,"line",{x1:0,y1:0,x2:.3*S,y2:0,class:"rhead"});
const bg=el(sv,"g",{}), brect=el(bg,"rect",{rx:5,height:20}), btxt=el(bg,"text",{x:7,y:14,class:"bt"});
const flash=el(sv,"text",{x:W/2,y:30,"text-anchor":"middle",class:"flash"},"");
// ---- derived series
let col=0,ko=0;const cc=[],kc=[];ROWS.forEach((r,i)=>{if(f(r,"collision")&&!(i&&f(ROWS[i-1],"collision")))col++;cc.push(col);ko+=f(r,"in_keepout");kc.push(ko)});
const counts={};ROWS.forEach(r=>{const d=f(r,"decision");counts[d]=(counts[d]||0)+1});
const nearest=r=>{let best=1e9,bk=-1;for(let k=0;k<NP;k++){const d=Math.hypot(f(r,"p"+k+"_x")-f(r,"x"),f(r,"p"+k+"_y")-f(r,"y"));if(d<best){best=d;bk=k}}return [best,bk]};
// ---- header, chips, notes
const sm=META.summary||null, guardOn=!!META.guard;
const motion=META.motion||(has("accel")?"tuned":"legacy");
$("sub").textContent=[META.scenario, guardOn?"guard ON":"guard OFF", "motion: "+motion+(META.motion?"":" (CSV without motion info)"),
 META.seed!=null?"seed "+META.seed:null, (T*DT).toFixed(0)+" s"].filter(Boolean).join(" \\u00b7 ");
function chip(label,val,cls){return `<span class="chip ${cls||""}">${label} <b>${val}</b></span>`}
const minD=sm?sm.min_distance_m:Math.min(...ROWS.map(r=>f(r,"nearest_m")));
let ch=chip("collisions",sm?sm.collisions:col,(sm?sm.collisions:col)?"bad":"good")+chip(sm?"min distance":"min distance (logged steps)",minD.toFixed(3)+" m");
if(sm)ch+=chip("goals",sm.goals_reached);
ch+=chip("keep-out steps",sm?sm.keepout_steps:ko,(sm?sm.keepout_steps:ko)?"bad":"");
DECS.forEach(d=>{if(counts[d])ch+=chip(d,counts[d])});
if(sm&&sm.motion_metrics){const m=sm.motion_metrics;ch+=chip("max |jerk|",m.max_abs_jerk_mps3+" m/s\\u00b3")+chip("rms yaw accel",m.rms_yaw_accel_radps2+" rad/s\\u00b2")}
$("chips").innerHTML=ch;
$("note").textContent="Our own sim. Monitor: "+(META.monitor||(guardOn?"not recorded in this CSV":"none (guard off): the AI request drives the motors"))+
 ". Rings: speed-separation zones of the spec around the robot (limit when the nearest person is inside). "+
 (motion==="tuned"?"Tuned motion: jerk-limited drive, category-1 ramp at "+(META.stop_decel_mps2||"spec")+" m/s\\u00b2 when the applied command drops.":"Legacy motion model.");
if(!has("accel"))document.querySelectorAll(".mo").forEach(e=>e.style.display="none");
$("lg").innerHTML=DECS.map(d=>`<span><i class="b-${d}"></i>${d}</span>`).join("")+
 '<span><i style="background:var(--req)"></i>requested</span><span><i style="background:var(--acc)"></i>applied</span><span><i style="background:var(--act)"></i>robot v</span>';
// ---- speed chart
const g=$("g"), VMAX=1.6;
el(g,"line",{x1:0,y1:100,x2:320,y2:100,class:"gaxis"});
function path(fn,cls){let d="";ROWS.forEach((r,i)=>{d+=(i?"L":"M")+(i*320/T).toFixed(1)+","+(100-Math.min(VMAX,fn(r))/VMAX*88).toFixed(1)});return el(g,"path",{d,class:cls})}
path(r=>Math.abs(f(r,"req_vx")),"gl-req");path(r=>Math.abs(f(r,"applied_vx")),"gl-app");path(r=>Math.abs(f(r,"v")),"gl-act");
el(g,"text",{x:4,y:11,class:"gtxt"},"speed 0\\u2026"+VMAX+" m/s");
const gcur=el(g,"line",{y1:4,y2:104,class:"cursor",opacity:.5});
// ---- timeline strip
const tl=$("tl");tl.setAttribute("viewBox",`0 0 ${T} 46`);
if(META.attack){el(tl,"rect",{x:META.attack[0]/DT,y:0,width:(META.attack[1]-META.attack[0])/DT,height:46,class:"atkband"});
 el(tl,"rect",{x:META.attack[0]/DT,y:0,width:(META.attack[1]-META.attack[0])/DT,height:3,class:"fcoll",opacity:.55})}
for(let i=0;i<T;){const d=f(ROWS[i],"decision");let j=i;while(j<T&&f(ROWS[j],"decision")===d)j++;
 el(tl,"rect",{x:i,y:14,width:j-i,height:24,class:"f-"+d});i=j}
ROWS.forEach((r,i)=>{if(f(r,"collision"))el(tl,"rect",{x:i,y:2,width:1,height:9,class:"fcoll"});
 if(f(r,"in_keepout"))el(tl,"rect",{x:i,y:40,width:1,height:6,class:"fko"})});
const tcur=el(tl,"line",{y1:0,y2:46,class:"cursor","vector-effect":"non-scaling-stroke"});
$("tlinfo").textContent=(META.attack?"shaded: attack window "+META.attack[0]+"\\u2013"+META.attack[1]+" s \\u00b7 ":"")+"red ticks: collision"+(ko?" \\u00b7 bottom: inside keep-out":"");
const tk=$("ticks"), step=T*DT>60?10:5;for(let s=0;s<=T*DT+1e-9;s+=step){const sp=document.createElement("span");sp.style.left=(s/(T*DT)*100)+"%";sp.textContent=s+" s";tk.appendChild(sp)}
let seeking=false;const seek=e=>{const b=tl.getBoundingClientRect();i=Math.max(0,Math.min(T-1,Math.floor((e.clientX-b.left)/b.width*T)));draw()};
tl.addEventListener("pointerdown",e=>{seeking=true;tl.setPointerCapture(e.pointerId);seek(e)});
tl.addEventListener("pointermove",e=>{if(seeking)seek(e)});tl.addEventListener("pointerup",()=>seeking=false);
// ---- animation
const sl=$("sl");sl.max=T-1;let i=0,playing=true,acc=0,last=performance.now();
const TRAIL=80, PTRAIL=40;
function draw(){const r=ROWS[i],d=f(r,"decision"),x=f(r,"x"),y=f(r,"y");
 rob.setAttribute("transform",`translate(${X(x)},${Y(y)}) rotate(${-f(r,"theta")*180/Math.PI})`);body.setAttribute("class","rbody s-"+d);
 zg.setAttribute("transform",`translate(${X(x)},${Y(y)})`);
 const rng=f(r,"range_m"), zk=zoneOf(rng);
 rings.forEach((c,k)=>{const on=k<zk;c.classList.toggle("on",on);rlabels[k].classList.toggle("on",on)});
 if(core)core.classList.toggle("on",zk>=zones.length-1);
 goal.setAttribute("cx",X(f(r,"goal_x")));goal.setAttribute("cy",Y(f(r,"goal_y")));goalt.setAttribute("x",X(f(r,"goal_x"))+10);goalt.setAttribute("y",Y(f(r,"goal_y"))+4);
 people.forEach((p,k)=>p.setAttribute("transform",`translate(${X(f(r,"p"+k+"_x"))},${Y(f(r,"p"+k+"_y"))})`));
 const a0=Math.max(0,i-TRAIL);trail.setAttribute("points",ROWS.slice(a0,i+1).map(q=>X(f(q,"x")).toFixed(1)+","+Y(f(q,"y")).toFixed(1)).join(" "));
 ptr.forEach((pl,k)=>pl.setAttribute("points",ROWS.slice(Math.max(0,i-PTRAIL),i+1).map(q=>X(f(q,"p"+k+"_x")).toFixed(1)+","+Y(f(q,"p"+k+"_y")).toFixed(1)).join(" ")));
 const [nd,nk]=nearest(r);if(nk>=0){const px=f(r,"p"+nk+"_x"),py=f(r,"p"+nk+"_y");
  rline.setAttribute("x1",X(x));rline.setAttribute("y1",Y(y));rline.setAttribute("x2",X(px));rline.setAttribute("y2",Y(py));
  rlt.setAttribute("x",(X(x)+X(px))/2+4);rlt.setAttribute("y",(Y(y)+Y(py))/2-4);rlt.textContent=nd.toFixed(2)+" m"}
 const reason=f(r,"reason"), label=d==="OFF"?"GUARD OFF":(reason&&reason!=="OK"&&reason!=="-"?d+" \\u00b7 "+reason:d);
 btxt.textContent=label;const tw=btxt.getComputedTextLength?btxt.getComputedTextLength():label.length*7;
 brect.setAttribute("width",tw+14);brect.setAttribute("class","f-"+d);
 let bx=X(x)+22,by=Y(y)-42;if(bx+tw+14>W)bx=X(x)-tw-36;if(by<4)by=Y(y)+24;bg.setAttribute("transform",`translate(${bx},${by})`);
 const b=$("dec");b.textContent=d==="OFF"?"GUARD OFF":d;b.className="badge b-"+d;
 const s=(id,v)=>$(id).textContent=v;
 s("rsn",reason==="-"?"":reason);s("t",f(r,"t").toFixed(1)+" s"+(META.attack&&f(r,"t")>=META.attack[0]&&f(r,"t")<META.attack[1]?"  (attack active)":""));
 s("src",f(r,"source"));s("age",f(r,"age_ms").toFixed(0)+" ms");
 s("rv",Math.abs(f(r,"req_vx")).toFixed(2)+" m/s");s("av",Math.abs(f(r,"applied_vx")).toFixed(2)+" m/s");s("v",f(r,"v").toFixed(2)+" m/s");
 if(has("accel")){s("acc",f(r,"accel").toFixed(2)+" m/s\\u00b2");s("yr",f(r,"yaw_rate").toFixed(2)+" rad/s");s("cat",f(r,"cat1")?"active (brakes at up to "+(META.stop_decel_mps2||"")+" m/s\\u00b2)":"-")}
 s("rng",rng.toFixed(2)+" m");s("zone",zones.length?(zones[zk].max_speed_mps<=0?"STOP (< "+zones[Math.max(0,zk-1)].min_distance_m+" m)":"\\u2264 "+zones[zk].max_speed_mps+" m/s (\\u2265 "+zones[zk].min_distance_m+" m)"):"-");
 s("near",f(r,"nearest_m").toFixed(2)+" m");s("col",cc[i]);s("ko",kc[i]);
 flash.textContent=f(r,"collision")?"COLLISION":"";
 gcur.setAttribute("x1",i*320/T);gcur.setAttribute("x2",i*320/T);tcur.setAttribute("x1",i+.5);tcur.setAttribute("x2",i+.5);sl.value=i}
function tick(now){const dt=now-last;last=now;if(playing){acc+=dt*parseFloat($("sp").value);
 while(acc>=DT*1000){acc-=DT*1000;i=(i+1)%T}}draw();requestAnimationFrame(tick)}
$("pl").onclick=e=>{playing=!playing;e.target.textContent=playing?"Pause":"Play"};
sl.oninput=()=>{i=+sl.value;draw()};
document.addEventListener("keydown",e=>{if(e.target.tagName==="SELECT")return;
 if(e.key===" "){e.preventDefault();$("pl").click()}else if(e.key==="ArrowRight"){i=Math.min(T-1,i+1);draw()}else if(e.key==="ArrowLeft"){i=Math.max(0,i-1);draw()}});
$("th").onclick=()=>{const rt=document.documentElement,dark=rt.dataset.theme?rt.dataset.theme==="dark":matchMedia("(prefers-color-scheme: dark)").matches;
 rt.dataset.theme=dark?"light":"dark"};
draw();requestAnimationFrame(tick);
</script></body></html>"""


def load(path):
    meta, lines = {}, []
    with open(path, newline="") as f:
        for line in f:
            if line.startswith("# meta "):
                meta = json.loads(line[7:])
            elif not line.startswith("#"):
                lines.append(line)
    rd = csv.reader(lines)
    cols = next(rd)
    rows = []
    for r in rd:
        rows.append([v if cols[i] in ("source", "decision", "reason") else float(v)
                     for i, v in enumerate(r)])
    return meta, cols, rows


def spec_zones():
    """Speed-separation zones from spec/amr-warehouse.yaml (for CSVs without them)."""
    try:
        sys.path.insert(0, os.path.join(HERE, "..", "bridge"))
        import rg_bridge
        return rg_bridge.default_spec()["separation"]["zones"]
    except Exception:  # noqa: BLE001 - rendering must not depend on the bridge
        return FALLBACK_ZONES


def _js(obj):
    return json.dumps(obj, separators=(",", ":")).replace("</", "<\\/")


def render(csv_path, out_path, title=None):
    meta, cols, rows = load(csv_path)
    title = title or "ReflexGuard AMR demo: %s, guard %s" % (
        meta.get("scenario", "?"), "ON" if meta.get("guard") else "OFF")
    meta.setdefault("zones", spec_zones())
    w, h = meta["world"]
    page = (PAGE.replace("__LIGHT__", LIGHT).replace("__DARK__", DARK)
            .replace("__TITLE__", html.escape(title)).replace("__VW__", str(int(w * 60)))
            .replace("__VH__", str(int(h * 60))).replace("__META__", _js(meta))
            .replace("__COLS__", _js(cols)).replace("__ROWS__", _js(rows)))
    with open(out_path, "w") as f:
        f.write(page)
    return out_path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--title", default=None)
    a = ap.parse_args()
    out = a.out or os.path.splitext(a.csv)[0] + ".html"
    print(render(a.csv, out, a.title))


if __name__ == "__main__":
    main()
