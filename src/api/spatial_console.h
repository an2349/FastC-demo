#pragma once

namespace fastc {
namespace {

// Frontend tự chứa hoàn toàn: không CDN, không tài nguyên ngoài, không mô hình
// người giả. Cấu hình hình học KHÔNG được coi là dữ liệu sống; scene chỉ xuất
// hiện khi /health báo ít nhất một node fresh.
const char kSpatialConsoleHtml[] = R"FASTCUI(<!doctype html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#05070b">
<title>FastC Spatial</title>
<style>
:root{color-scheme:dark;--bg:#05070b;--ink:#f4f6f8;--dim:#89919d;--faint:#4d5561;--blue:#3287ff;--green:#43e887;--yellow:#ffd84a;--red:#ff6b62}
*{box-sizing:border-box}html,body{margin:0;width:100%;height:100%;overflow:hidden;background:var(--bg)}body{font-family:Inter,ui-sans-serif,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;color:var(--ink);-webkit-font-smoothing:antialiased}
button{font:inherit;color:inherit}.shell{position:relative;width:100%;height:100%;isolation:isolate;background:radial-gradient(ellipse at 50% 44%,#0b111b 0,#06090e 48%,#030508 100%)}
#scene{position:absolute;z-index:0;inset:0;width:100%;height:100%;display:block;touch-action:none;cursor:grab}#scene.grabbing{cursor:grabbing}
.topbar{position:absolute;z-index:20;inset:0 0 auto;display:flex;justify-content:space-between;align-items:flex-start;padding:24px 28px;pointer-events:none;isolation:isolate;transform:translateZ(0)}.identity,.actions{position:relative;z-index:21}.identity{display:flex;align-items:center;gap:13px}.mark{width:29px;height:29px;display:grid;place-items:center;border:1px solid rgba(255,255,255,.28);font:700 9px/1 monospace;letter-spacing:.08em}.identity h1{margin:0;font-size:14px;line-height:1.05;letter-spacing:.04em}.identity p{margin:5px 0 0;color:var(--dim);font-size:9px;letter-spacing:.16em;text-transform:uppercase}
.actions{display:flex;align-items:center;gap:10px;pointer-events:auto}.connection{height:34px;display:flex;align-items:center;gap:8px;padding:0 12px;color:var(--dim);font-size:10px;letter-spacing:.05em;background:rgba(5,7,11,.62);backdrop-filter:blur(12px)}.connection i{width:6px;height:6px;border-radius:50%;background:var(--red)}.connection.online i{background:var(--green);box-shadow:0 0 12px rgba(67,232,135,.8)}
.icon-button{height:34px;border:1px solid rgba(255,255,255,.15);background:rgba(5,7,11,.62);padding:0 13px;cursor:pointer;font-size:10px;letter-spacing:.08em;text-transform:uppercase;backdrop-filter:blur(12px)}.icon-button:hover{border-color:rgba(255,255,255,.42)}
.empty-state{position:absolute;z-index:3;inset:0;display:grid;place-items:center;pointer-events:none;transition:opacity .2s}.empty-state.hide{opacity:0}.empty-copy{text-align:center;transform:translateY(-5px)}.empty-copy i{display:block;width:7px;height:7px;margin:0 auto 16px;border-radius:50%;background:#343b46}.empty-copy strong{display:block;font-size:12px;font-weight:520;letter-spacing:.08em}.empty-copy span{display:block;margin-top:7px;color:#626b77;font-size:9px;letter-spacing:.13em;text-transform:uppercase}
.scene-ui{position:absolute;z-index:3;inset:0;pointer-events:none;opacity:1;transition:opacity .2s}.scene-ui.hide{opacity:0}.readout{position:absolute;left:28px;top:92px}.readout b{display:block;font-size:9px;letter-spacing:.16em;text-transform:uppercase}.readout span{display:block;margin-top:6px;color:var(--dim);font:10px/1.4 ui-monospace,SFMono-Regular,Menlo,monospace}
.lower-left{position:absolute;left:28px;bottom:27px;display:flex;align-items:flex-end;gap:28px}.legend{display:grid;gap:8px;color:var(--dim);font-size:9px;letter-spacing:.08em;text-transform:uppercase}.legend span{display:flex;align-items:center;gap:8px}.legend i{width:5px;height:5px;border-radius:50%}.sensors{display:flex;gap:9px}.sensor{display:flex;align-items:center;gap:5px;color:#66707d;font:9px/1 ui-monospace,SFMono-Regular,Menlo,monospace}.sensor i{width:5px;height:5px;border-radius:50%;background:#303844}.sensor.live{color:#9fc5ff}.sensor.live i{background:var(--blue);box-shadow:0 0 8px rgba(50,135,255,.65)}
.gesture{position:absolute;right:28px;bottom:29px;color:#69727e;font-size:8px;letter-spacing:.13em;text-transform:uppercase}
.targets{position:absolute;z-index:5;left:50%;bottom:24px;display:flex;gap:9px;max-width:min(720px,65vw);overflow-x:auto;transform:translateX(-50%);scrollbar-width:none;pointer-events:auto}.targets:empty{display:none}.targets::-webkit-scrollbar{display:none}.target{min-width:190px;padding:12px 14px;border:1px solid rgba(255,255,255,.12);background:rgba(5,7,11,.72);backdrop-filter:blur(14px);cursor:pointer}.target:hover{border-color:rgba(255,216,74,.42)}.target-head{display:flex;justify-content:space-between;align-items:center;font-size:10px}.target-name{display:flex;align-items:center;gap:7px;font-weight:650}.target-name i{width:6px;height:6px;border-radius:50%;background:var(--yellow);box-shadow:0 0 9px rgba(255,216,74,.75)}.target-bpm{color:var(--yellow);font:600 11px/1 ui-monospace,SFMono-Regular,Menlo,monospace}.target-meta{display:flex;justify-content:space-between;gap:12px;margin-top:9px;color:var(--dim);font:9px/1.3 ui-monospace,SFMono-Regular,Menlo,monospace}.target-meta .unknown{color:#d3b86d}
@media(max-width:720px){.topbar{padding:16px}.identity p{display:none}.connection span{display:none}.connection{padding:0 11px}.icon-button{padding:0 10px}.readout{left:16px;top:70px}.lower-left{left:16px;bottom:16px}.gesture{display:none}.targets{left:16px;right:0;bottom:58px;max-width:none;transform:none;padding-right:16px}.target{min-width:176px}.legend{display:none}}
</style>
</head>
<body>
<main class="shell">
  <canvas id="scene" aria-label="Bản đồ cảm biến 3D"></canvas>
  <header class="topbar">
    <div class="identity"><div class="mark">FC</div><div><h1>FastC Spatial</h1><p>Wi-Fi sensing field</p></div></div>
    <div class="actions"><div id="connection" class="connection"><i></i><span id="connectionText">Đang kết nối</span></div><button id="resetView" class="icon-button" type="button">Đặt lại góc nhìn</button></div>
  </header>
  <section id="emptyState" class="empty-state"><div class="empty-copy"><i></i><strong>Chưa có dữ liệu CSI</strong><span>Không gian tọa độ vẫn đang hoạt động</span></div></section>
  <section id="sceneUi" class="scene-ui hide">
    <div class="readout"><b>Hệ tọa độ OXYZ</b><span id="roomSize">—</span></div>
    <div class="lower-left">
      <div class="legend"><span><i style="background:#3287ff"></i>Node</span><span><i style="background:#43e887"></i>AP</span><span><i style="background:#ffd84a"></i>Người</span></div>
      <div id="sensors" class="sensors"></div>
    </div>
    <div class="gesture">Kéo xoay · Shift/kéo phải pan · Cuộn zoom</div>
  </section>
  <section id="targets" class="targets" aria-live="polite"></section>
</main>
<script>
'use strict';
const $=q=>document.querySelector(q),canvas=$('#scene'),ctx=canvas.getContext('2d',{alpha:true});
const state={site:null,health:null,persons:[],stream:false,lastEvent:0,mode:'BOOT'};
const camera={az:-2.26,el:.48,distance:15,target:[0,1.2,0],home:null};
let pointers=new Map(),gesture=null,pickables=[],clickStart=null;

function freshIds(){return new Set(((state.health&&state.health.nodes)||[]).filter(n=>n.fresh).map(n=>Number(n.id)))}
function deriveMode(){const live=freshIds().size>0;if(!state.site||!state.health)return'BOOT';if(!live)return'NO_DATA';return state.persons.length?'LIVE_TARGETS':'LIVE_EMPTY'}
function bounds(){return state.site&&state.site.room?state.site.room:{lo:{x:-5,y:0,z:-5},hi:{x:5,y:3,z:5}}}
function updateMode(){const next=deriveMode(),wasLive=state.mode==='LIVE_EMPTY'||state.mode==='LIVE_TARGETS';if(wasLive&&(next==='NO_DATA'||next==='BOOT'))state.persons=[];state.mode=next;const live=state.mode==='LIVE_EMPTY'||state.mode==='LIVE_TARGETS',hasSpace=!!state.site;$('#emptyState').classList.toggle('hide',live);$('#sceneUi').classList.toggle('hide',!hasSpace);$('#targets').style.display=live&&state.persons.length?'flex':'none'}

function setHome(){const b=bounds(),center=[(b.lo.x+b.hi.x)/2,(b.lo.y+b.hi.y)/2,(b.lo.z+b.hi.z)/2],span=Math.hypot(b.hi.x-b.lo.x,b.hi.y-b.lo.y,b.hi.z-b.lo.z);camera.home={az:-2.26,el:.48,distance:Math.max(6,span*1.2),target:center};resetCamera()}
function resetCamera(){if(!camera.home)return;camera.az=camera.home.az;camera.el=camera.home.el;camera.distance=camera.home.distance;camera.target=camera.home.target.slice()}
function fitCanvas(){const d=Math.min(window.devicePixelRatio||1,2),w=Math.max(1,canvas.clientWidth),h=Math.max(1,canvas.clientHeight),W=Math.round(w*d),H=Math.round(h*d);if(canvas.width!==W||canvas.height!==H){canvas.width=W;canvas.height=H}ctx.setTransform(d,0,0,d,0,0);return[w,h]}
function unit(v){const n=Math.hypot(...v)||1;return v.map(x=>x/n)}
function cross(a,b){return[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
function makeView(w,h){const ce=Math.cos(camera.el),eye=[camera.target[0]+camera.distance*ce*Math.cos(camera.az),camera.target[1]+camera.distance*Math.sin(camera.el),camera.target[2]+camera.distance*ce*Math.sin(camera.az)],forward=unit(camera.target.map((x,i)=>x-eye[i])),right=unit(cross(forward,[0,1,0])),up=cross(right,forward),focal=Math.min(w,h)*.92,depth=p=>{const d=p.map((x,i)=>x-eye[i]);return d[0]*forward[0]+d[1]*forward[1]+d[2]*forward[2]};return{w,h,eye,forward,right,up,focal,depth,project(p){const d=p.map((x,i)=>x-eye[i]),z=d[0]*forward[0]+d[1]*forward[1]+d[2]*forward[2];if(z<=.04)return null;const k=focal/z;return{x:w*.5+k*(d[0]*right[0]+d[1]*right[1]+d[2]*right[2]),y:h*.51-k*(d[0]*up[0]+d[1]*up[1]+d[2]*up[2]),z,k}}}}

function solidLine(view,a,b,color,width=1){const A=view.project(a),B=view.project(b);if(!A||!B)return;ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(A.x,A.y);ctx.lineTo(B.x,B.y);ctx.stroke()}
function clipScreen(A,B,w,h){let lo=0,hi=1;const dx=B.x-A.x,dy=B.y-A.y;for(const[p,q]of[[-dx,A.x+3],[dx,w+3-A.x],[-dy,A.y+3],[dy,h+3-A.y]]){if(!p){if(q<0)return null;continue}const t=q/p;if(p<0){if(t>hi)return null;lo=Math.max(lo,t)}else{if(t<lo)return null;hi=Math.min(hi,t)}}return[lo,hi]}
function dottedSegment(view,a,b,major=false,lod=true){let A=a.slice(),B=b.slice(),za=view.depth(A),zb=view.depth(B);if(za<=.05&&zb<=.05)return;if(za<=.05||zb<=.05){const t=(.051-za)/(zb-za),p=A.map((v,i)=>v+(B[i]-v)*t);if(za<=.05){A=p;za=.051}else{B=p;zb=.051}}if(lod){const far=view.focal/22;if(za>=far&&zb>=far)return;if(za>far||zb>far){const t=(far-za)/(zb-za),p=A.map((v,i)=>v+(B[i]-v)*t);if(za>far){A=p;za=far}else{B=p;zb=far}}}const PA=view.project(A),PB=view.project(B);if(!PA||!PB)return;const clip=clipScreen(PA,PB,view.w,view.h);if(!clip)return;const dx=PB.x-PA.x,dy=PB.y-PA.y,x0=PA.x+dx*clip[0],y0=PA.y+dy*clip[0],x1=PA.x+dx*clip[1],y1=PA.y+dy*clip[1],g=ctx.createLinearGradient(x0,y0,x1,y1),alpha=major?.24:.095;g.addColorStop(0,'rgba(132,153,178,0)');g.addColorStop(.18,'rgba(132,153,178,'+alpha+')');g.addColorStop(.82,'rgba(132,153,178,'+alpha+')');g.addColorStop(1,'rgba(132,153,178,0)');ctx.strokeStyle=g;ctx.lineWidth=major?1:.65;ctx.beginPath();ctx.moveTo(x0,y0);ctx.lineTo(x1,y1);ctx.stroke()}
function integerRange(lo,hi){const out=[];for(let v=Math.ceil(lo);v<=Math.floor(hi);v++)out.push(v);return out}
function drawCoordinatePlanes(view,b){
  // Lưới không dùng room.bounds làm khung. Mỗi mặt phẳng mở rộng quanh target
  // theo camera và mờ dần theo bán kính, vì vậy không có mép vuông bao ngoài.
  const r=Math.max(10,camera.distance*2.4),cx=camera.target[0],cy=camera.target[1],cz=camera.target[2];
  // XY tại z=0
  for(const x of integerRange(cx-r,cx+r))dottedSegment(view,[x,cy-r,0],[x,cy+r,0],x===0,true);
  for(const y of integerRange(cy-r,cy+r))dottedSegment(view,[cx-r,y,0],[cx+r,y,0],y===0,true);
  // XZ tại y=0
  for(const x of integerRange(cx-r,cx+r))dottedSegment(view,[x,0,cz-r],[x,0,cz+r],x===0,true);
  for(const z of integerRange(cz-r,cz+r))dottedSegment(view,[cx-r,0,z],[cx+r,0,z],z===0,true);
  // YZ tại x=0
  for(const y of integerRange(cy-r,cy+r))dottedSegment(view,[0,y,cz-r],[0,y,cz+r],y===0,{a:1,b:2,ca:cy,cb:cz,radius:r});
  for(const z of integerRange(cz-r,cz+r))dottedSegment(view,[0,cy-r,z],[0,cy+r,z],z===0,{a:1,b:2,ca:cy,cb:cz,radius:r});
}
function axis(view,to,color,label){solidLine(view,[0,0,0],to,color,1.35);const p=view.project(to),o=view.project([0,0,0]);if(!p||!o)return;const angle=Math.atan2(p.y-o.y,p.x-o.x);ctx.fillStyle=color;ctx.beginPath();ctx.moveTo(p.x,p.y);ctx.lineTo(p.x-8*Math.cos(angle-.42),p.y-8*Math.sin(angle-.42));ctx.lineTo(p.x-8*Math.cos(angle+.42),p.y-8*Math.sin(angle+.42));ctx.closePath();ctx.fill();ctx.font='600 10px ui-monospace,monospace';ctx.fillText(label,p.x+7,p.y-7)}
function drawAxes(view,b){const lx=Math.max(1,Math.min(2,b.hi.x)),ly=Math.max(1,Math.min(2,b.hi.y)),lz=Math.max(1,Math.min(2,b.hi.z));axis(view,[lx,0,0],'#ff6d66','X');axis(view,[0,ly,0],'#62e797','Y');axis(view,[0,0,lz],'#5598ff','Z');const o=view.project([0,0,0]);if(o){ctx.fillStyle='#f4f6f8';ctx.font='600 9px ui-monospace,monospace';ctx.fillText('O',o.x-12,o.y+14)}}
function glow(view,pos,color,radius,label,id,pulse=1){const p=view.project(pos);if(!p)return;const beat=.96+.04*Math.sin(performance.now()*.0022*pulse),r=Math.max(5,Math.min(22,view.focal*radius/p.z))*beat,aura=ctx.createRadialGradient(p.x,p.y,0,p.x,p.y,r*3.7);aura.addColorStop(0,color+'a8');aura.addColorStop(.22,color+'42');aura.addColorStop(1,color+'00');ctx.fillStyle=aura;ctx.beginPath();ctx.arc(p.x,p.y,r*3.7,0,Math.PI*2);ctx.fill();const ball=ctx.createRadialGradient(p.x-r*.32,p.y-r*.38,1,p.x,p.y,r);ball.addColorStop(0,'#ffffff');ball.addColorStop(.2,color);ball.addColorStop(.78,color);ball.addColorStop(1,'#07100c');ctx.fillStyle=ball;ctx.beginPath();ctx.arc(p.x,p.y,r,0,Math.PI*2);ctx.fill();ctx.fillStyle='#e7ebef';ctx.font='500 9px ui-monospace,monospace';ctx.fillText(label,p.x+r+7,p.y+3);pickables.push({x:p.x,y:p.y,r:Math.max(15,r*1.5),pos,id})}
function node(view,n){const pos=[n.pos.x,n.pos.y,n.pos.z],p=view.project(pos);if(!p)return;ctx.shadowColor='#3287ff';ctx.shadowBlur=10;ctx.fillStyle='#3287ff';ctx.beginPath();ctx.arc(p.x,p.y,4.2,0,Math.PI*2);ctx.fill();ctx.shadowBlur=0;ctx.fillStyle='#9fc5ff';ctx.font='500 9px ui-monospace,monospace';ctx.fillText('N'+n.id,p.x+8,p.y+3);pickables.push({x:p.x,y:p.y,r:14,pos,id:'node-'+n.id})}
function diffuseUnknown(view,n,id){const pos=[n.pos.x,n.pos.y,n.pos.z],p=view.project(pos);if(!p)return;const r=34+3*Math.sin(performance.now()*.0018),g=ctx.createRadialGradient(p.x,p.y,1,p.x,p.y,r*2.5);g.addColorStop(0,'#ffd84a60');g.addColorStop(.34,'#ffd84a22');g.addColorStop(1,'#ffd84a00');ctx.fillStyle=g;ctx.beginPath();ctx.arc(p.x,p.y,r*2.5,0,Math.PI*2);ctx.fill();ctx.fillStyle='#dfc575';ctx.font='500 9px ui-monospace,monospace';ctx.fillText('Vị trí chưa xác định',p.x+18,p.y-16);pickables.push({x:p.x,y:p.y,r:26,pos,id})}

function renderScene(now){requestAnimationFrame(renderScene);const[w,h]=fitCanvas();ctx.clearRect(0,0,w,h);pickables=[];if(!state.site)return;const view=makeView(w,h),b=bounds(),fresh=freshIds();drawCoordinatePlanes(view,b);drawAxes(view,b);if(state.mode!=='LIVE_EMPTY'&&state.mode!=='LIVE_TARGETS')return;const layers=[];(state.site.nodes||[]).filter(n=>fresh.has(Number(n.id))).forEach(n=>layers.push({z:view.project([n.pos.x,n.pos.y,n.pos.z])?.z||0,fn:()=>node(view,n)}));if(state.site.ap&&state.site.ap.known){const p=[state.site.ap.pos.x,state.site.ap.pos.y,state.site.ap.pos.z];layers.push({z:view.project(p)?.z||0,fn:()=>glow(view,p,'#43e887',.2,'AP','ap',.8)})}for(const person of state.persons){if(person.position){const p=[person.position.x,person.position.y,person.position.z],r=Math.max(.16,Math.min(.42,Number(person.position_rms)||.2));layers.push({z:view.project(p)?.z||0,fn:()=>glow(view,p,'#ffd84a',r,'#'+person.id+'  '+Number(person.breathing_bpm||0).toFixed(1)+' bpm','person-'+person.id,1.1)})}else{const n=(state.site.nodes||[]).find(x=>Number(x.id)===Number(person.strongest_node)&&fresh.has(Number(x.id)));if(n)layers.push({z:view.project([n.pos.x,n.pos.y,n.pos.z])?.z||0,fn:()=>diffuseUnknown(view,n,'person-'+person.id)})}}layers.sort((a,b)=>b.z-a.z).forEach(x=>x.fn())}

function pan(dx,dy){const view=makeView(canvas.clientWidth,canvas.clientHeight),scale=camera.distance/Math.max(320,Math.min(canvas.clientWidth,canvas.clientHeight));for(let i=0;i<3;i++)camera.target[i]+=(-view.right[i]*dx+view.up[i]*dy)*scale}
canvas.addEventListener('contextmenu',e=>e.preventDefault());
canvas.addEventListener('pointerdown',e=>{canvas.setPointerCapture?.(e.pointerId);pointers.set(e.pointerId,{x:e.clientX,y:e.clientY});gesture={x:e.clientX,y:e.clientY,pan:e.button===2||e.shiftKey,moved:false};clickStart={x:e.clientX,y:e.clientY};canvas.classList.add('grabbing')});
canvas.addEventListener('pointermove',e=>{const old=pointers.get(e.pointerId);pointers.set(e.pointerId,{x:e.clientX,y:e.clientY});if(pointers.size===2){const p=[...pointers.values()],d=Math.hypot(p[0].x-p[1].x,p[0].y-p[1].y),cx=(p[0].x+p[1].x)/2,cy=(p[0].y+p[1].y)/2;if(!gesture||gesture.pinch==null){gesture={pinch:d,cx,cy,moved:true};return}camera.distance=Math.max(.7,camera.distance*gesture.pinch/Math.max(1,d));pan(cx-gesture.cx,cy-gesture.cy);gesture={pinch:d,cx,cy,moved:true};return}if(!old||!gesture)return;const dx=e.clientX-old.x,dy=e.clientY-old.y;if(Math.hypot(e.clientX-clickStart.x,e.clientY-clickStart.y)>4)gesture.moved=true;if(gesture.pan)pan(dx,dy);else{camera.az-=dx*.0075;camera.el=Math.max(-1.4,Math.min(1.4,camera.el+dy*.006))}});
function endPointer(e){pointers.delete(e.pointerId);if(!pointers.size){gesture=null;canvas.classList.remove('grabbing')}}canvas.addEventListener('pointerup',endPointer);canvas.addEventListener('pointercancel',endPointer);
canvas.addEventListener('wheel',e=>{e.preventDefault();camera.distance=Math.max(.7,camera.distance*Math.exp(e.deltaY*.001))},{passive:false});
canvas.addEventListener('click',e=>{if(!clickStart||Math.hypot(e.clientX-clickStart.x,e.clientY-clickStart.y)>4)return;const r=canvas.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top;let best=null,dist=Infinity;for(const p of pickables){const d=Math.hypot(x-p.x,y-p.y);if(d<p.r&&d<dist){best=p;dist=d}}if(best)camera.target=best.pos.slice()});
$('#resetView').onclick=resetCamera;

function esc(v){return String(v).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]))}
function renderOverlay(){updateMode();const ids=freshIds(),hasCsi=ids.size>0,nodes=(state.site&&state.site.nodes)||[];$('#connection').classList.toggle('online',hasCsi);$('#connectionText').textContent=hasCsi?'CSI trực tiếp':(state.stream?'Chờ CSI':'Đang kết nối lại');$('#sensors').innerHTML=nodes.map(n=>'<span class="sensor '+(ids.has(Number(n.id))?'live':'')+'"><i></i>N'+esc(n.id)+'</span>').join('');if(state.site){const b=bounds();$('#roomSize').textContent=(b.hi.x-b.lo.x).toFixed(1)+' × '+(b.hi.y-b.lo.y).toFixed(1)+' × '+(b.hi.z-b.lo.z).toFixed(1)+' m  ·  grid 1 m'}const active=state.mode==='LIVE_TARGETS'?state.persons:[];$('#targets').innerHTML=active.map(p=>{const known=!!p.position,pos=known?Number(p.position.x).toFixed(2)+', '+Number(p.position.y).toFixed(2)+', '+Number(p.position.z).toFixed(2):'Gần N'+esc(p.strongest_node),conf=Math.round(Math.max(0,Math.min(1,Number(p.confidence)||0))*100);return'<article class="target" data-id="'+esc(p.id)+'"><div class="target-head"><span class="target-name"><i></i>Đối tượng '+esc(p.id)+'</span><span class="target-bpm">'+Number(p.breathing_bpm||0).toFixed(1)+' bpm</span></div><div class="target-meta"><span class="'+(known?'':'unknown')+'">'+pos+'</span><span>'+conf+'%</span></div></article>'}).join('');document.querySelectorAll('.target').forEach(el=>el.onclick=()=>{const p=state.persons.find(x=>String(x.id)===el.dataset.id);if(p&&p.position)camera.target=[p.position.x,p.position.y,p.position.z]})}
async function fetchSite(){try{const r=await fetch('/api/v1/nodes',{cache:'no-store'});if(!r.ok)throw Error();state.site=await r.json();setHome();renderOverlay()}catch(_){setTimeout(fetchSite,1600)}}
async function fetchHealth(){try{const r=await fetch('/api/v1/health',{cache:'no-store'});if(!r.ok)throw Error();state.health=await r.json();renderOverlay()}catch(_){state.health=null;renderOverlay()}}
fetchSite();fetchHealth();setInterval(fetchHealth,1500);setInterval(renderOverlay,1000);
const stream=new EventSource('/api/v1/stream');stream.onopen=()=>{state.stream=true;renderOverlay()};stream.onerror=()=>{state.stream=false;renderOverlay()};stream.onmessage=e=>{try{const d=JSON.parse(e.data);state.persons=Array.isArray(d.persons)?d.persons:[];state.lastEvent=Date.now();state.stream=true;renderOverlay()}catch(_){}};
requestAnimationFrame(renderScene);
</script>
</body>
</html>)FASTCUI";

}  // namespace
}  // namespace fastc
