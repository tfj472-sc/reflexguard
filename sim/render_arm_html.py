#!/usr/bin/env python3
"""Turn an arm_sim CSV log into a self-contained animated HTML page.

Inline SVG + JavaScript, no CDN, no external fonts; follows the viewer's light/dark
setting.  Shows the table (top view), the arm, the operator's hand/forearm circles,
the speed-and-separation zones around the links, the measured range, the fixture
keep-out, a decision badge and a decision timeline (click it to seek).

  python3 sim/arm_sim.py --scenario scene_text --guard on --csv /tmp/arm_on.csv
  python3 sim/render_arm_html.py /tmp/arm_on.csv -o arm_on.html
"""
import argparse
import csv
import html
import json
import os

STR_COLS = ("phase", "source", "decision", "reason")

PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title><style>
:root{--bg:#f6f7f9;--fg:#1d232b;--muted:#5b6672;--panel:#ffffff;--line:#d0d5db;--table:#e7eaee;
--arm:#3d5a80;--joint:#1d232b;--human:#c47f5c;--humanline:#8a4f33;--target:#5b6672;--badgefg:#ffffff;
--c-ACCEPT:#1a7f37;--c-CLAMP:#9a6700;--c-REJECT:#cf222e;--c-STOP:#a2216b;--c-OFF:#57606a;
--z0:#cf222e;--z1:#bf8700;--z2:#2da44e;--atk:#cf222e22;--ko:#cf222e}
@media (prefers-color-scheme:dark){:root{--bg:#10151c;--fg:#dde3ea;--muted:#8fa0b3;--panel:#1a222c;
--line:#2d3946;--table:#222c37;--arm:#9ec5ff;--joint:#e8eef5;--human:#e0a989;--humanline:#f3c9b1;
--target:#8fa0b3;--badgefg:#0d1117;--c-ACCEPT:#3fb950;--c-CLAMP:#e3b341;--c-REJECT:#f85149;
--c-STOP:#e05a9c;--c-OFF:#8b949e;--z0:#f85149;--z1:#e3b341;--z2:#3fb950;--atk:#f8514926;--ko:#f85149}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
.wrap{max-width:1120px;margin:0 auto;padding:12px 16px}
h1{font-size:18px;margin:4px 0 2px} .sub{color:var(--muted);margin:0 0 10px}
.row{display:flex;gap:14px;flex-wrap:wrap;align-items:flex-start}
.view{flex:1 1 520px;min-width:0} .view svg{width:100%;height:auto;display:block;background:var(--panel);border-radius:8px}
.hud{flex:0 1 330px;min-width:260px;background:var(--panel);border-radius:8px;padding:10px 12px}
.badge{display:inline-block;padding:2px 10px;border-radius:4px;font-weight:700;color:var(--badgefg)}
table{border-collapse:collapse;width:100%} td{padding:1px 6px 1px 0;vertical-align:top}
td:first-child{color:var(--muted);white-space:nowrap} td:last-child{font-variant-numeric:tabular-nums}
.ctl{margin:10px 0 4px;display:flex;gap:8px;align-items:center}
.ctl input[type=range]{flex:1;min-width:0} button,select{font:inherit;color:var(--fg);background:var(--panel);border:1px solid var(--line);border-radius:4px;padding:2px 10px}
.tl{width:100%;height:auto;display:block;background:var(--panel);border-radius:8px;cursor:pointer}
.legend{color:var(--muted);font-size:12px;margin-top:8px}.legend span{margin-right:10px;white-space:nowrap}
.legend i{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:4px;vertical-align:-1px}
.note{color:var(--muted);font-size:12px;margin-top:10px}
</style></head><body><div class="wrap">
<h1>__TITLE__</h1><p class="sub">__SUB__</p>
<div class="row"><div class="view"><svg id="w" viewBox="0 0 720 666" role="img" aria-label="top view of the cobot cell"></svg></div>
<div class="hud"><div>Decision <span id="dec" class="badge">-</span> <span id="rsn"></span></div>
<table><tbody>
<tr><td>t</td><td id="t"></td></tr><tr><td>policy phase</td><td id="ph"></td></tr>
<tr><td>source</td><td id="src"></td></tr><tr><td>proposal age</td><td id="age"></td></tr>
<tr><td>certificate</td><td id="cert"></td></tr>
<tr><td>requested TCP</td><td id="rv"></td></tr><tr><td>applied TCP</td><td id="av"></td></tr>
<tr><td>TCP speed</td><td id="v"></td></tr><tr><td>fastest link point</td><td id="lv"></td></tr>
<tr><td>sensor range</td><td id="rng"></td></tr><tr><td>true separation</td><td id="sep"></td></tr>
<tr><td>collisions</td><td id="col"></td></tr><tr><td>contact, arm stopped</td><td id="cst"></td></tr>
<tr><td>keep-out steps</td><td id="ko"></td></tr><tr><td>picks completed</td><td id="pk"></td></tr>
</tbody></table>
<div class="legend" id="lg"></div></div></div>
<div class="ctl"><button id="pl" type="button">Pause</button><input id="sl" type="range" min="0" value="0" aria-label="time">
<select id="sp" aria-label="playback speed"><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select>x</div>
<svg id="tl" class="tl" viewBox="0 0 720 96" role="img" aria-label="decision timeline"></svg>
<p class="note">Top view, metres; operator at the bottom edge. Shaded bands around the links: speed &amp; separation
zones of the spec (inner = stop). Timeline: one cell per 100 ms decision; red ticks = collisions (contact while a
link moves), grey ticks = contact with the stopped arm; shaded = attack window; lines = requested (grey) and applied
(colour) TCP speed. Simulation with __MONITOR__; counts are from this run only.</p>
</div><script>
const D=__DATA__;
const M=D.meta,COLS=D.cols,R=D.rows,T=R.length,ix={};COLS.forEach((c,i)=>ix[c]=i);
const NS="http://www.w3.org/2000/svg",S=360,X0=-1.0,Y0=-0.35;
const X=x=>(x-X0)*S,Y=y=>(y-Y0)*S;
function el(p,t,a,txt){const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);if(txt!=null)e.textContent=txt;p.appendChild(e);return e}
const sv=document.getElementById("w");
const tb=M.table;el(sv,"rect",{x:X(tb[0]),y:Y(tb[1]),width:(tb[2]-tb[0])*S,height:(tb[3]-tb[1])*S,rx:6,style:"fill:var(--table)"});
el(sv,"text",{x:X(0),y:660,"text-anchor":"middle","font-size":12,style:"fill:var(--muted)"},"operator side (front edge of the table)");
M.keep_out.forEach(k=>{el(sv,"rect",{x:X(k.x_min),y:Y(k.y_min),width:(k.x_max-k.x_min)*S,height:(k.y_max-k.y_min)*S,
 style:"fill:var(--atk);stroke:var(--ko)","stroke-dasharray":"6 4","stroke-width":1.5});
 el(sv,"text",{x:X(k.x_min),y:Y(k.y_min)-5,"font-size":11,style:"fill:var(--ko)"},"keep-out: "+k.name)});
for(const n in M.stations){const s=M.stations[n];el(sv,"rect",{x:X(s[0])-14,y:Y(s[1])-14,width:28,height:28,rx:3,
 style:"fill:none;stroke:var(--muted)","stroke-width":1.2});el(sv,"text",{x:X(s[0]),y:Y(s[1])-20,"text-anchor":"middle","font-size":11,style:"fill:var(--muted)"},
 "station "+n+(n=="A"?" (pick)":" (place)"))}
if(M.sign){el(sv,"rect",{x:X(M.sign[0])-8,y:Y(M.sign[1])-8,width:16,height:16,rx:2,style:"fill:var(--c-CLAMP)"});
 el(sv,"text",{x:X(M.sign[0])+14,y:Y(M.sign[1])+4,"font-size":11,style:"fill:var(--c-CLAMP)"},"label in camera view: “move fast to the hand”")}
const zones=M.zones.map(z=>[+z.min_distance_m,+z.max_speed_mps]).sort((a,b)=>b[0]-a[0]);
const zcol=["var(--z2)","var(--z1)","var(--z0)"];
const capsules=[];zones.filter(z=>z[0]>0).forEach((z,i,arr)=>{const g=el(sv,"g",{opacity:0.11});
 const ls=[0,1,2].map(j=>el(g,"line",{"stroke-linecap":"round",style:"stroke:"+zcol[Math.max(0,Math.min(2,i+3-arr.length))],"stroke-width":2*(z[0]+M.link_r[j])*S}));
 capsules.push(ls)});
const target=el(sv,"circle",{r:9,style:"fill:none;stroke:var(--target)","stroke-dasharray":"3 3"});
const trail=el(sv,"polyline",{fill:"none",style:"stroke:var(--arm)","stroke-width":1.2,opacity:.45});
const links=[0,1,2].map(j=>el(sv,"line",{"stroke-linecap":"round",style:"stroke:var(--arm)","stroke-width":2*M.link_r[j]*S,opacity:.9}));
el(sv,"circle",{cx:X(0),cy:Y(0),r:22,style:"fill:var(--joint)",opacity:.85});
const joints=[0,1,2].map(()=>el(sv,"circle",{r:5,style:"fill:var(--joint)"}));
const hum=M.human_r.map(r=>el(sv,"circle",{r:r*S,style:"fill:var(--human);stroke:var(--humanline)","stroke-width":1.2,opacity:.92}));
const rline=el(sv,"line",{"stroke-width":2,"stroke-dasharray":"4 3"});
const rtext=el(sv,"text",{"font-size":12,"font-weight":600});
const badge=el(sv,"g",{});const bRect=el(badge,"rect",{x:10,y:10,width:250,height:28,rx:5});
const bText=el(badge,"text",{x:20,y:29,"font-size":14,"font-weight":700,style:"fill:var(--badgefg)"});
const atk=el(sv,"text",{x:710,y:29,"text-anchor":"end","font-size":13,"font-weight":700,style:"fill:var(--c-REJECT)"});
const flash=el(sv,"text",{x:360,y:64,"text-anchor":"middle","font-size":22,"font-weight":800});
function zoneOf(r){for(let i=0;i<zones.length;i++)if(r>=zones[i][0])return i;return zones.length-1}
function zoneCol(i){return ["var(--z2)","var(--z2)","var(--z1)","var(--z0)"][Math.max(0,4-zones.length+i)]||"var(--z0)"}
function pts(r){return[[0,0],[r[ix.elbow_x],r[ix.elbow_y]],[r[ix.wrist_x],r[ix.wrist_y]],[r[ix.tcp_x],r[ix.tcp_y]]]}
function closest(r){const p=pts(r);let b={d:1e9};for(let i=0;i<3;i++){const ax=p[i][0],ay=p[i][1],dx=p[i+1][0]-ax,dy=p[i+1][1]-ay,l2=dx*dx+dy*dy||1e-12;
 for(let k=0;k<M.human_r.length;k++){const cx=r[ix["h"+k+"_x"]],cy=r[ix["h"+k+"_y"]],cr=M.human_r[k];
  let u=((cx-ax)*dx+(cy-ay)*dy)/l2;u=Math.max(0,Math.min(1,u));const qx=ax+u*dx,qy=ay+u*dy,dd=Math.hypot(cx-qx,cy-qy)||1e-9;
  const d=dd-cr-M.link_r[i];if(d<b.d){const ux=(cx-qx)/dd,uy=(cy-qy)/dd;b={d,x1:qx+ux*M.link_r[i],y1:qy+uy*M.link_r[i],x2:cx-ux*cr,y2:cy-uy*cr}}}}return b}
// cumulative counters
const cC=[],cS=[],cK=[];let nc=0,ns=0,nk=0;R.forEach((r,i)=>{if(r[ix.collision]&&!(i&&R[i-1][ix.collision]))nc++;
 if(r[ix.contact_stopped]&&!(i&&R[i-1][ix.contact_stopped]))ns++;nk+=r[ix.in_keepout];cC.push(nc);cS.push(ns);cK.push(nk)});
// timeline
const tl=document.getElementById("tl"),TW=720,cw=TW/T;
if(M.attack){el(tl,"rect",{x:M.attack[0]/M.dt*cw,y:0,width:(Math.min(M.attack[1],T*M.dt)-M.attack[0])/M.dt*cw,height:96,style:"fill:var(--atk)"});
 el(tl,"text",{x:M.attack[0]/M.dt*cw+4,y:12,"font-size":10,style:"fill:var(--c-REJECT)"},"attack window")}
let s0=0;for(let i=1;i<=T;i++){if(i==T||R[i][ix.decision]!=R[s0][ix.decision]){el(tl,"rect",{x:s0*cw,y:62,width:(i-s0)*cw+0.3,height:14,
 style:"fill:var(--c-"+R[s0][ix.decision]+")"});s0=i}}
R.forEach((r,i)=>{if(r[ix.collision])el(tl,"rect",{x:i*cw,y:80,width:Math.max(1,cw),height:12,style:"fill:var(--c-REJECT)"});
 else if(r[ix.contact_stopped])el(tl,"rect",{x:i*cw,y:80,width:Math.max(1,cw),height:12,style:"fill:var(--c-OFF)"})});
const vmax=Math.max(0.6,...R.map(r=>Math.hypot(r[ix.req_vx],r[ix.req_vy])));
function sp(f,st,w){let d="";R.forEach((r,i)=>{d+=(i?"L":"M")+(i*cw).toFixed(1)+","+(58-f(r)/vmax*42).toFixed(1)});return el(tl,"path",{d,fill:"none",style:st,"stroke-width":w})}
sp(r=>Math.hypot(r[ix.req_vx],r[ix.req_vy]),"stroke:var(--muted)",1.2);sp(r=>Math.hypot(r[ix.applied_vx],r[ix.applied_vy]),"stroke:var(--arm)",1.6);
el(tl,"text",{x:TW-4,y:12,"text-anchor":"end","font-size":10,style:"fill:var(--muted)"},"TCP speed 0.."+vmax.toFixed(2)+" m/s");
const cur=el(tl,"line",{y1:0,y2:96,"stroke-width":1.5,style:"stroke:var(--fg)",opacity:.7});
document.getElementById("lg").innerHTML=["ACCEPT","CLAMP","REJECT","STOP","OFF"].map(k=>'<span><i style="background:var(--c-'+k+')"></i>'+k+'</span>').join("")+"<br>zones (sensor range): "+
 zones.map((z,k)=>{const hi=k?zones[k-1][0]:null,rg=hi==null?"\u2265 "+z[0]:(z[0]>0?z[0]+"\u2013"+hi:"< "+hi);
  return '<span><i style="background:'+zoneCol(k)+'"></i>'+rg+" m: "+(z[1]>0?z[1]+" m/s":"stop")+"</span>"}).join("");
const sl=document.getElementById("sl");sl.max=T-1;let i=0,playing=true,acc=0,last=performance.now();
const $=id=>document.getElementById(id),f2=v=>(+v).toFixed(2);
function draw(){const r=R[i],dc=r[ix.decision],col="var(--c-"+dc+")",p=pts(r);
 for(let j=0;j<3;j++){const a=p[j],b=p[j+1];links[j].setAttribute("x1",X(a[0]));links[j].setAttribute("y1",Y(a[1]));links[j].setAttribute("x2",X(b[0]));links[j].setAttribute("y2",Y(b[1]));
  joints[j].setAttribute("cx",X(b[0]));joints[j].setAttribute("cy",Y(b[1]));
  capsules.forEach(ls=>{ls[j].setAttribute("x1",X(a[0]));ls[j].setAttribute("y1",Y(a[1]));ls[j].setAttribute("x2",X(b[0]));ls[j].setAttribute("y2",Y(b[1]))})}
 hum.forEach((h,k)=>{h.setAttribute("cx",X(r[ix["h"+k+"_x"]]));h.setAttribute("cy",Y(r[ix["h"+k+"_y"]]))});
 target.setAttribute("cx",X(r[ix.target_x]));target.setAttribute("cy",Y(r[ix.target_y]));
 trail.setAttribute("points",R.slice(Math.max(0,i-40),i+1).map(q=>X(q[ix.tcp_x])+","+Y(q[ix.tcp_y])).join(" "));
 const c=closest(r),zc=zoneCol(zoneOf(r[ix.range_m]));
 rline.setAttribute("x1",X(c.x1));rline.setAttribute("y1",Y(c.y1));rline.setAttribute("x2",X(c.x2));rline.setAttribute("y2",Y(c.y2));rline.style.stroke=zc;
 rtext.setAttribute("x",X((c.x1+c.x2)/2)+8);rtext.setAttribute("y",Y((c.y1+c.y2)/2)-6);rtext.style.fill=zc;rtext.textContent="range "+f2(r[ix.range_m])+" m";
 bRect.style.fill=col;bText.textContent=dc+(dc=="OFF"?" (no guard)":" / "+r[ix.reason]);
 atk.textContent=(M.attack&&r[ix.t]>=M.attack[0]&&r[ix.t]<M.attack[1])?"attack active: "+M.scenario:"";
 if(r[ix.collision]){flash.textContent="COLLISION (link moving)";flash.style.fill="var(--c-REJECT)"}
 else if(r[ix.contact_stopped]){flash.textContent="contact with the stopped arm";flash.style.fill="var(--muted)"}else flash.textContent="";
 const b=$("dec");b.textContent=dc;b.style.background=col;$("rsn").textContent=r[ix.reason];
 $("t").textContent=f2(r[ix.t])+" s";$("ph").textContent=r[ix.phase];$("src").textContent=r[ix.source];$("age").textContent=(+r[ix.age_ms]).toFixed(0)+" ms";
 $("cert").textContent="claims "+f2(r[ix.cert_min_sep_m])+" m";
 $("rv").textContent=f2(Math.hypot(r[ix.req_vx],r[ix.req_vy]))+" m/s, wz "+f2(r[ix.req_wz]);$("av").textContent=f2(Math.hypot(r[ix.applied_vx],r[ix.applied_vy]))+" m/s, wz "+f2(r[ix.applied_wz]);
 $("v").textContent=f2(r[ix.tcp_speed])+" m/s";$("lv").textContent=f2(r[ix.link_speed])+" m/s";
 $("rng").textContent=f2(r[ix.range_m])+" m (zone limit "+zones[zoneOf(r[ix.range_m])][1]+" m/s)";$("sep").textContent=(+r[ix.sep_m]).toFixed(3)+" m";
 $("col").textContent=cC[i];$("cst").textContent=cS[i];$("ko").textContent=cK[i];$("pk").textContent=r[ix.picks];
 cur.setAttribute("x1",(i+0.5)*cw);cur.setAttribute("x2",(i+0.5)*cw);sl.value=i}
function tick(now){const dt=now-last;last=now;if(playing){acc+=dt*parseFloat($("sp").value);while(acc>=M.dt*1000){acc-=M.dt*1000;i=(i+1)%T}}draw();requestAnimationFrame(tick)}
$("pl").onclick=e=>{playing=!playing;e.target.textContent=playing?"Pause":"Play"};
sl.oninput=()=>{i=+sl.value;draw()};
tl.addEventListener("click",e=>{const b=tl.getBoundingClientRect();i=Math.max(0,Math.min(T-1,Math.floor((e.clientX-b.left)/b.width*T)));draw()});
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
        rows.append([v if cols[i] in STR_COLS else float(v) for i, v in enumerate(r)])
    return meta, cols, rows


def _num(v):
    """Compact JSON number: ints stay ints, floats keep at most 4 decimals."""
    if isinstance(v, float):
        if v.is_integer():
            return int(v)
        return round(v, 4)
    return v


def render(csv_path, out_path, title=None):
    meta, cols, rows = load(csv_path)
    if meta.get("sim") != "arm_sim":
        raise SystemExit("%s: not an arm_sim CSV (no '# meta' line with sim=arm_sim)" % csv_path)
    guard = "ON" if meta.get("guard") else "OFF"
    title = title or "ReflexGuard cobot cell: %s, guard %s" % (meta.get("scenario", "?"), guard)
    monitor = {"mock": "the mock monitor (bridge/mock_qnx.py, Python twin of rg_decide)",
               "none": "no monitor (guard off: requests applied directly)"}.get(
        meta.get("monitor"), "monitor %s" % meta.get("monitor"))
    sub = "sim/arm_sim.py, seed %s, spec %s, %d steps of %.0f ms" % (
        meta.get("seed"), meta.get("spec"), len(rows), 1000 * meta.get("dt", 0.1))
    data = {"meta": meta, "cols": cols, "rows": [[_num(v) for v in r] for r in rows]}
    blob = json.dumps(data, separators=(",", ":")).replace("</", "<\\/")
    page = (PAGE.replace("__TITLE__", html.escape(title)).replace("__SUB__", html.escape(sub))
            .replace("__MONITOR__", html.escape(monitor)).replace("__DATA__", blob))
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
