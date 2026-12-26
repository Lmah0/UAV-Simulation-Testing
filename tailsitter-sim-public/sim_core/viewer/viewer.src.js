import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {toCreasedNormals} from 'three/examples/jsm/utils/BufferGeometryUtils.js';
const $=i=>document.getElementById(i), V3=THREE.Vector3;
const rn=new THREE.WebGLRenderer({antialias:true,canvas:$('c')});rn.setPixelRatio(Math.min(devicePixelRatio,2));
const sc=new THREE.Scene();sc.background=new THREE.Color(0xcfdde6);sc.fog=new THREE.Fog(0xcfdde6,150,900);
const cam=new THREE.PerspectiveCamera(45,1,.02,3000);
sc.add(new THREE.HemisphereLight(0xffffff,0x8a9a86,2.1));const sun=new THREE.DirectionalLight(0xffffff,2.2);sun.position.set(3,8,5);sc.add(sun);
// ground that repeats under the aircraft
const cv=document.createElement('canvas');cv.width=cv.height=512;const g=cv.getContext('2d');g.fillStyle='#93a78c';g.fillRect(0,0,512,512);
g.strokeStyle='#839a7c';g.lineWidth=2;for(let i=0;i<=10;i++){g.beginPath();g.moveTo(i*51.2,0);g.lineTo(i*51.2,512);g.moveTo(0,i*51.2);g.lineTo(512,i*51.2);g.stroke()}
g.strokeStyle='#6d8567';g.lineWidth=7;g.strokeRect(0,0,512,512);
const tx=new THREE.CanvasTexture(cv);tx.wrapS=tx.wrapT=THREE.RepeatWrapping;tx.repeat.set(200,200);tx.anisotropy=8;tx.colorSpace=THREE.SRGBColorSpace;
const ground=new THREE.Mesh(new THREE.PlaneGeometry(2000,2000),new THREE.MeshLambertMaterial({map:tx}));ground.rotation.x=-Math.PI/2;sc.add(ground);
const pad=new THREE.Mesh(new THREE.RingGeometry(1.2,1.4,48),new THREE.MeshBasicMaterial({color:0xffffff}));pad.rotation.x=-Math.PI/2;pad.position.y=.02;sc.add(pad);
const sh=new THREE.Mesh(new THREE.CircleGeometry(.45,32),new THREE.MeshBasicMaterial({color:0,transparent:true,opacity:.3}));sh.rotation.x=-Math.PI/2;sc.add(sh);
const plumb=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new V3,new V3(0,-1,0)]),new THREE.LineBasicMaterial({color:0x34495a,transparent:true,opacity:.35}));sc.add(plumb);
// aircraft, in body axes: x forward, y right, z down
const ac=new THREE.Group();sc.add(ac);const el={},props=[],arrows=[];
const mats={body:0xe9edf0,elev:0xe4572e};
const [meta,buf]=await Promise.all([fetch('mesh.json').then(r=>r.json()),fetch('mesh.bin').then(r=>r.arrayBuffer())]);
const Z=meta.span/.9,Tm=meta.max_thrust,W4=meta.weight/4;document.title=meta.name+' live view';
for(const p of meta.parts){let q=new THREE.BufferGeometry();q.setAttribute('position',new THREE.BufferAttribute(new Float32Array(buf,p.start*12,p.count*3).slice(),3));
 q=toCreasedNormals(q,.6);const e=p.name.startsWith('elev');const m=new THREE.Mesh(q,new THREE.MeshStandardMaterial({color:mats[e?'elev':p.name],roughness:.6,side:THREE.DoubleSide}));
 if(p.hinge)m.position.set(...p.hinge);if(e)el[p.name.slice(4)]=m;ac.add(m)}
const CCW=meta.motors.map(m=>m.ccw?1:-1),R=meta.prop/2;
meta.motors.forEach((mt,j)=>{const [x,y,z]=mt.p;$('l'+j).textContent='M'+(j+1)+' '+(z>0?'lower':'upper')+' '+(y>0?'R':'L');const h=new THREE.Group();h.position.set(x,y,z);
 const d=new THREE.Mesh(new THREE.CircleGeometry(R,40),new THREE.MeshBasicMaterial({color:0x22313d,transparent:true,opacity:.16,side:THREE.DoubleSide,depthWrite:false}));d.rotation.y=Math.PI/2;h.add(d);
 const b=new THREE.Mesh(new THREE.BoxGeometry(.004,R*1.98,R*.14),new THREE.MeshStandardMaterial({color:0x22313d}));h.add(b);ac.add(h);props.push(b);
 const a=new THREE.Mesh(new THREE.CylinderGeometry(.007,.007,1,10),new THREE.MeshBasicMaterial({color:0x1f7a8c}));a.rotation.z=-Math.PI/2;const ag=new THREE.Group();a.position.x=.5;ag.add(a);ag.position.set(x+.004,y,z);ac.add(ag);arrows.push(ag)});
const N=20000,tp=new Float32Array(N*3),tg=new THREE.BufferGeometry();tg.setAttribute('position',new THREE.BufferAttribute(tp,3));const trail=new THREE.Line(tg,new THREE.LineBasicMaterial({color:0xe4572e}));trail.frustumCulled=false;sc.add(trail);
// data: every state is kept so the flight can be rewound
let H=[],live=true,at=0,speed=0,lastMsg=0,view='chase';
const es=new EventSource('stream');es.onmessage=e=>{const s=JSON.parse(e.data);if(s.s){status(s);return}if(H.length&&s.t<H[H.length-1].t-.01){H=[];live=true}H.push(s);lastMsg=performance.now()};
// flight status and manual control
let man=false,K={};
function status(s){$('st').hidden=false;$('mode').textContent=(MODES[s.mode]||s.mode||'Connecting')+(s.armed?'':', motors off');$('step').textContent=s.step;$('note').textContent=s.note;$('ttl').textContent=(s.kind==='auto'?'Automatic test':'Manual control')+': '+s.tune;
 man=s.kind==='manual';$('keys').hidden=!man}
const MODES={QHOVER:'Hover',FBWA:'Forward flight',QLAND:'Landing',MANUAL:'Manual',QSTABILIZE:'Hover, stabilize'};
const send=o=>fetch('cmd',{method:'POST',headers:{'X-Tailsitter-Sim':'1'},body:JSON.stringify(o)}).catch(()=>{});
const KM={ArrowUp:'up',ArrowDown:'down',ArrowLeft:'left',ArrowRight:'right',KeyW:'w',KeyA:'a',KeyS:'s',KeyD:'d'},AM={Digit1:'takeoff',Digit2:'hover',Digit3:'forward',Digit4:'land',KeyR:'restart'};
const act=a=>{live=true;send({a})};document.querySelectorAll('[data-a]').forEach(b=>b.onclick=()=>{act(b.dataset.a);b.blur()});
const paint=()=>document.querySelectorAll('[data-k]').forEach(e=>e.classList.toggle('on',!!K[e.dataset.k]));
addEventListener('keydown',e=>{if(!man||e.ctrlKey||e.metaKey||e.altKey)return;if(KM[e.code]){e.preventDefault();if(document.activeElement!==document.body)document.activeElement.blur();if(!K[KM[e.code]]){K[KM[e.code]]=1;live=true;send({k:K});paint()}}else if(AM[e.code]&&!e.repeat){e.preventDefault();act(AM[e.code])}});
const drop=()=>{K={};if(man)send({k:K});paint()};
addEventListener('keyup',e=>{if(KM[e.code]){delete K[KM[e.code]];send({k:K});paint()}});addEventListener('blur',drop);setInterval(()=>{if(man&&Object.keys(K).length)send({k:K})},200);
const M=new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().set(0,1,0,0, 0,0,-1,0, -1,0,0,0, 0,0,0,1));
const w=p=>new V3(p[1],-p[2],-p[0]);
const ctl=new OrbitControls(cam,rn.domElement);ctl.enableDamping=true;ctl.minDistance=.8;ctl.maxDistance=400;cam.position.set(2.2,1.6,3.2);
const pos=new V3,prev=new V3;let first=true,head=0,lastN=-1;
function setView(v){view=v;document.querySelectorAll('[data-v]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.v===v));first=true}
document.querySelectorAll('[data-v]').forEach(b=>b.onclick=()=>setView(b.dataset.v));
const sl=$('sl');sl.oninput=()=>{live=false;speed=0;at=+sl.value};
$('live').onclick=()=>{live=true};$('play').onclick=()=>{if(live)live=false,speed=0;else speed=speed?0:+$('rate').value};$('rate').onchange=()=>{if(speed)speed=+$('rate').value};
const fmt=(x,d=0)=>(Math.abs(x)<.5*10**-d?0:x).toFixed(d);
function size(){const W=innerWidth,h=innerHeight;rn.setSize(W,h,false);cam.aspect=W/h;cam.updateProjectionMatrix()}addEventListener('resize',size);size();
let ot=performance.now();
function find(t){let a=0,b=H.length-1;while(a<b){const m=(a+b+1)>>1;H[m].t<=t?a=m:b=m-1}return a}
function frame(now){const dt=Math.min(.1,(now-ot)/1000);ot=now;
 const stale=now-lastMsg>2000;$('wait').hidden=H.length>0;
 if(H.length){const T0=H[0].t,T1=H[H.length-1].t;
  if(live)at+=Math.max(-1,Math.min(1,(T1-.06-at)))*(Math.abs(T1-at)>1?1:Math.min(1,dt*12))+ (Math.abs(T1-at)>1?(T1-.06-at)-Math.max(-1,Math.min(1,(T1-.06-at))):0);
  else{at=Math.min(T1,at+dt*speed);if(at>=T1)speed=0}
  at=Math.max(T0,Math.min(T1,at));const i=find(at),a=H[i],b=H[Math.min(i+1,H.length-1)],k=b.t>a.t?(at-a.t)/(b.t-a.t):0,lp=(x,y)=>x+(y-x)*k;
  prev.copy(pos);pos.lerpVectors(w(a.p),w(b.p),k);
  const qa=new THREE.Quaternion(a.q[1],a.q[2],a.q[3],a.q[0]),qb=new THREE.Quaternion(b.q[1],b.q[2],b.q[3],b.q[0]);
  ac.position.copy(pos);ac.quaternion.copy(M).multiply(qa.slerp(qb,k));
  const dL=lp(a.de[0],b.de[0]),dR=lp(a.de[1],b.de[1]);for(const n in el)el[n].rotation.y=-(n[1]==='L'?dL:dR)*Math.PI/180;
  const run=live&&!stale||speed>0;let tot=0;a.T.forEach((f,j)=>{const v=lp(f,b.T[j]);tot+=v;arrows[j].scale.set(Math.max(.001,v/W4*.23*Z),1,1);arrows[j].visible=v>.02*W4;if(run)props[j].rotation.x-=CCW[j]*Math.min(26,Math.sqrt(Math.max(0,v/Tm))*60)*dt;
   $('m'+j).style.height=Math.max(0,Math.min(100,v/Tm*100))+'%';$('n'+j).textContent=fmt(v,1)});
  const h=Math.max(0,pos.y);sh.position.set(pos.x,.03,pos.z);sh.material.opacity=.32*Math.max(.25,1-h/80);sh.scale.setScalar(1+h/40);plumb.position.copy(pos);plumb.scale.y=Math.max(.01,pos.y);
  ground.position.set(Math.round(pos.x/10)*10,0,Math.round(pos.z/10)*10);
  if(i!==lastN){lastN=i;const s=Math.max(0,i-N+1);let c=0;for(let j=s;j<=i;j++){const p=H[j].p;tp[c++]=p[1];tp[c++]=-p[2];tp[c++]=-p[0]}tg.setDrawRange(0,i-s+1);tg.attributes.position.needsUpdate=true}
  const vel=w(b.v),sp=Math.hypot(vel.x,vel.z);
  if(first){ctl.target.copy(pos);const f=sp>2?new V3(vel.x,0,vel.z).normalize():new V3(0,0,-1).applyQuaternion(new THREE.Quaternion());const r=new V3(-f.z,0,f.x);
   cam.position.copy(pos).add(view==='side'?r.multiplyScalar(3.1*Z).add(new V3(0,.4*Z,0)):view==='far'?r.multiplyScalar(45).add(f.multiplyScalar(-35)).add(new V3(0,14,0)):f.multiplyScalar(-2.6*Z).add(r.multiplyScalar(1.3*Z)).add(new V3(0,Z,0)));
   if(cam.position.y<.3)cam.position.y=.3;first=false}
  else{const d=pos.clone().sub(prev);if(view!=='far')cam.position.add(d);else cam.position.add(d.multiplyScalar(.97));ctl.target.copy(pos);
   if(view==='chase'&&sp>4&&run){const want=Math.atan2(-vel.x,-vel.z)+.45,o=cam.position.clone().sub(pos),cur=Math.atan2(o.x,o.z);let e=want-cur;e=Math.atan2(Math.sin(e),Math.cos(e));o.applyAxisAngle(new V3(0,1,0),e*Math.min(1,dt*1.2));cam.position.copy(pos).add(o)}}
  const nose=new V3(1,0,0).applyQuaternion(ac.quaternion);
  $('alt').textContent=fmt(-lp(a.p[2],b.p[2])-(H[0].p[2]<-1?0:-H[0].p[2]),1);$('as').textContent=fmt(lp(a.V,b.V),1);$('pit').textContent=fmt(Math.asin(Math.max(-1,Math.min(1,nose.y)))*57.2958);
  $('vs').textContent=fmt(vel.y,1);$('eL').textContent=fmt(dL);$('eR').textContent=fmt(dR);$('tot').textContent=fmt(tot,1);
  sl.min=T0;sl.max=T1;sl.step=.02;if(document.activeElement!==sl||live||speed)sl.value=at;$('tm').textContent=at.toFixed(1)+' s';
  $('live').setAttribute('aria-pressed',live);$('live').textContent=stale?'Sim stopped':'Live';$('play').textContent=live||speed?'Pause':'Play';
 }
 ctl.update();if(cam.position.y<.1)cam.position.y=.1;rn.render(sc,cam);requestAnimationFrame(frame)}
requestAnimationFrame(frame);window.__v={H,seek:t=>{live=false;at=t},set:h=>{H=h;lastMsg=performance.now()},setView};
