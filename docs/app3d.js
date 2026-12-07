/* Pupster 3D: the two design models and the hardware viewer.
   Units are millimetres, Y up. Mesh files are Z up and get turned upright when placed. */
(function(){
'use strict';
const api=(function(){
if(!window.THREE){document.querySelectorAll('.stage3d .hint').forEach(h=>h.textContent='3D viewer unavailable');return null;}
if(THREE.ColorManagement)THREE.ColorManagement.legacyMode=false;
var reduce=matchMedia('(prefers-reduced-motion: reduce)').matches;

/* ---------- materials and helpers ---------- */
const M=(c,o={})=>new THREE.MeshStandardMaterial(Object.assign({color:c,roughness:.55,metalness:.1},o));
const MAT={
  carbon:M(0x1d1d20,{roughness:.42,metalness:.25}),
  bell:M(0xb8262c,{roughness:.32,metalness:.75}),
  stator:M(0x2a2a2e,{roughness:.4,metalness:.6}),
  alu:M(0xb9bcc2,{roughness:.3,metalness:.9}),
  black:M(0x151517,{roughness:.6}),
  prop:M(0x55585e,{roughness:.35,metalness:.1}),
  printed:M(0xefeee9,{roughness:.62}),
  pcb:M(0x1a1c22,{roughness:.5}),
  esc:M(0x4b2a7a,{roughness:.45}),
  gold:M(0xd9b45a,{roughness:.35,metalness:.8}),
  yellow:M(0xf2c21b,{roughness:.45}),
  redw:M(0xb81414,{roughness:.5}),
  lipo:M(0x22252a,{roughness:.7}),
  label:M(0x3f8f4a,{roughness:.55}),
  screen:M(0x86b8d8,{roughness:.2,emissive:0x15334a}),
  grey:M(0x2d3038,{roughness:.5}),
  white:M(0xe9e9e9,{roughness:.5}),
  pink:M(0xd03aa8,{roughness:.5}),
};
const RB=THREE.RoundedBoxGeometry;
function box(w,h,d,m,r){const g=(RB&&r)?new RB(w,h,d,3,Math.min(r,w/2-.01,h/2-.01,d/2-.01)):new THREE.BoxGeometry(w,h,d);return new THREE.Mesh(g,m);}
function cyl(r1,r2,h,m,seg=48){return new THREE.Mesh(new THREE.CylinderGeometry(r1,r2,h,seg),m);}
function at(o,x,y,z){o.position.set(x,y,z);return o;}

/* ---------- procedural parts (Y up, mm) ---------- */
function motor(g){
  g.add(at(cyl(17,17,3,MAT.stator),0,1.5,0));
  g.add(at(cyl(16.5,17.5,18,MAT.bell),0,12,0));
  for(let k=0;k<12;k++){const f=box(1.4,12,4,MAT.stator);const a=k/12*Math.PI*2;f.position.set(Math.cos(a)*17.2,12,Math.sin(a)*17.2);f.rotation.y=-a;g.add(f);}
  g.add(at(cyl(10,12,3,MAT.bell),0,22.5,0));
  g.add(at(cyl(2.5,2.5,14,MAT.alu,16),0,28,0));
  g.add(at(cyl(5,5,6,MAT.alu,6),0,32,0));
}
function blade(len){const s=new THREE.Shape();s.moveTo(0,-7);s.bezierCurveTo(len*.3,-16,len*.7,-12,len,-3);s.quadraticCurveTo(len+3,0,len,3);s.bezierCurveTo(len*.7,10,len*.3,13,0,7);s.lineTo(0,-7);
  const m=new THREE.Mesh(new THREE.ExtrudeGeometry(s,{depth:2,bevelEnabled:true,bevelSize:.6,bevelThickness:.6,bevelSegments:2,curveSegments:24}),MAT.prop);m.rotation.x=-Math.PI/2;return m;}
function prop(g){g.add(cyl(9,9,8,MAT.prop));for(let k=0;k<3;k++){const p=new THREE.Group();const b=blade(122);b.rotation.z=.14;p.add(b);p.rotation.y=k*2*Math.PI/3;g.add(p);}}
function frame(g,withMotors=true){
  for(let k=0;k<4;k++){const a=Math.PI/4+k*Math.PI/2;const piv=new THREE.Group();piv.rotation.y=a;g.add(piv);
    const arm=box(200,5,24,MAT.carbon,1.5);arm.position.x=112;piv.add(arm);
    const pad=cyl(15,15,5,MAT.carbon);pad.position.x=212;piv.add(pad);
    if(withMotors){const mm=new THREE.Group();motor(mm);mm.position.set(212,2.5,0);piv.add(mm);}}
  g.add(at(box(78,3,118,MAT.carbon,4),0,-4,0));
  g.add(at(box(70,3,110,MAT.carbon,4),0,36,0));
  for(const[x,z]of[[28,46],[-28,46],[28,-46],[-28,-46]])g.add(at(cyl(2.6,2.6,37,MAT.alu,12),x,16,z));
}
function stack(g){
  g.add(at(box(44,6,44,MAT.esc,2),0,3,0));
  for(const[x,z]of[[15.25,15.25],[-15.25,15.25],[15.25,-15.25],[-15.25,-15.25]]){g.add(at(cyl(1.6,1.6,16,MAT.alu,12),x,11,z));g.add(at(cyl(3.2,3.2,3,MAT.bell,16),x,19,z));}
  g.add(at(box(37,2,37,MAT.pcb,1),0,15,0));g.add(at(box(9,1.4,9,MAT.grey,.5),0,16.6,0));
  g.add(at(box(8,3.5,7,MAT.alu,1),17,16,-6));
  const cap=cyl(5,5,20,MAT.black,24);cap.rotation.z=Math.PI/2;g.add(at(cap,-34,5,8));
  g.add(at(box(16,9,21,MAT.yellow,2),-54,5,-10));
}
function gps(g){g.add(at(box(25,7,25,MAT.black,3),0,3.5,0));g.add(at(box(18,3,18,MAT.gold,1),0,8.5,0));
  const ar=new THREE.Mesh(new THREE.ConeGeometry(3,7,3),MAT.white);ar.rotation.x=Math.PI/2;g.add(at(ar,0,10.5,-9));
  const lead=cyl(1.2,1.2,40,MAT.black,8);lead.rotation.x=Math.PI/2;g.add(at(lead,0,2,32));}
function radio(g){
  g.add(at(box(150,46,110,MAT.grey,14),0,0,0));
  g.add(at(box(70,26,40,MAT.grey,10),0,-26,-30));
  g.add(at(box(50,2,28,MAT.screen,1),0,23.5,28));
  for(const x of[-40,40]){g.add(at(cyl(16,16,3,MAT.black),x,24,-12));g.add(at(cyl(2.2,2.2,26,MAT.alu,12),x,37,-12));g.add(at(cyl(5,5,9,MAT.black),x,52,-12));}
  for(const x of[-62,-50,50,62])g.add(at(cyl(1.8,1.8,14,MAT.alu,8),x,29,-46));
  const ant=cyl(3,2,64,MAT.black,12);ant.rotation.x=-.35;g.add(at(ant,0,44,-60));
  g.add(at(box(46,14,24,MAT.black,3),112,-12,40));
}
function battery(g){
  g.add(box(140,43,55,MAT.lipo,4));
  g.add(at(box(96,1,46,MAT.label,.4),0,21.6,0));
  g.add(at(box(16,45,57,MAT.black,2),-32,0,0));
  for(const[z,m]of[[7,MAT.redw],[-7,MAT.black]]){const l=cyl(3,3,52,m,12);l.rotation.z=Math.PI/2;g.add(at(l,96,6,z));}
  g.add(at(box(18,10,24,MAT.yellow,2),128,6,0));
  g.add(at(box(14,4,9,MAT.white,1),82,-8,22));
}
function charger(g){
  g.add(box(124,46,112,M(0x232a35,{roughness:.5}),10));
  g.add(at(box(54,2,32,MAT.screen,1),-16,23.5,-14));
  for(let k=0;k<4;k++)g.add(at(cyl(5,5,4,MAT.white),-32+k*20,24,26));
  [[-40,MAT.redw],[-24,MAT.black]].forEach(([z,m])=>{const j=cyl(5,5,8,m);j.rotation.z=Math.PI/2;g.add(at(j,63,4,z));});
  for(let k=0;k<6;k++)g.add(at(box(1.5,22,4,MAT.black),-62.5,0,-30+k*12));
}
function tube(g){const t=cyl(5,5,500,MAT.carbon,40);t.rotation.z=Math.PI/2;g.add(t);
  for(let k=0;k<4;k++){const c=cyl(5,5,95,MAT.carbon,40);c.rotation.z=Math.PI/2;g.add(at(c,-150+k*100,0,34));}}
function spool(g){for(const y of[-31,31])g.add(at(cyl(100,100,5,MAT.black,64),0,y,0));
  g.add(cyl(86,86,57,M(0x0b0b0c,{roughness:.22,metalness:.2}),64));g.add(cyl(27,27,72,MAT.grey,48));}
const builders={frame,motor,prop,stack,gps,radio,battery,charger,tube,spool};

/* ---------- mesh files ---------- */
const b64=t=>{const s=atob(t),u=new Uint8Array(s.length);for(let k=0;k<s.length;k++)u[k]=s.charCodeAt(k);return u.buffer;};
const geoCache={};
function loadGeo(url){
  if(!geoCache[url])geoCache[url]=fetch(url).then(r=>{if(!r.ok)throw new Error(url);return r.json()}).then(d=>{
    const q=new Uint16Array(b64(d.v));const pos=new Float32Array(q.length);
    for(let k=0;k<q.length;k++){const a=k%3;pos[k]=d.min[a]+q[k]/65535*d.scale[a];}
    const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.BufferAttribute(pos,3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(b64(d.i)),1));
    if(d.c){const ci=new Uint8Array(b64(d.c));const pal=[new THREE.Color(0xb3261e),new THREE.Color(0x232428),new THREE.Color(0x1f8f45)];
      const col=new Float32Array(ci.length*3);for(let k=0;k<ci.length;k++){const c=pal[ci[k]]||pal[0];col[k*3]=c.r;col[k*3+1]=c.g;col[k*3+2]=c.b;}
      g.setAttribute('color',new THREE.BufferAttribute(col,3));}
    g.computeVertexNormals();return g;});
  return geoCache[url];
}
/* a Z-up mesh file placed upright; scale: 1000 for files in metres */
async function upright(url,mat,scale=1){const g=await loadGeo(url);const m=new THREE.Mesh(g,mat);m.scale.setScalar(scale);const w=new THREE.Group();w.rotation.x=-Math.PI/2;w.add(m);return w;}
const pupperMat=()=>M(0xffffff,{vertexColors:true,roughness:.5,metalness:.05});
const PUPPER='meshes/pupper_v3_col.json';

async function buildPupper(){return upright(PUPPER,pupperMat(),1000);}

/* Pupper with the flight kit, placed from the Pupster Onshape assembly (Z up, mm).
   The CAD frame is the URDF frame raised 180.3 mm; printed parts are the current print set
   (front brackets v15, adapter plate v7b, rear clamp v8, tube rings), mapped from their print orientation. */
function placed(geo,mat,m){const o=new THREE.Mesh(geo,mat);o.matrixAutoUpdate=false;o.matrix.set(...m,0,0,0,1);return o;}
async function buildPupster(){
  const z=new THREE.Group();
  const [pg,clamp,brR,brL,plate,ring]=await Promise.all([loadGeo(PUPPER),loadGeo('meshes/rear_clamp_plate_v8.json'),loadGeo('meshes/front_bracket_R_v15.json'),loadGeo('meshes/front_bracket_L_v15.json'),loadGeo('meshes/frame_adapter_plate_v7b.json'),loadGeo('meshes/tube_ring.json')]);
  const pup=new THREE.Mesh(pg,pupperMat());pup.scale.setScalar(1000);pup.position.z=180.3;z.add(pup);
  const P=MAT.printed;
  // rear clamp v8 across the back: sockets (±43, 0) -> (-63.6, ±43)
  z.add(placed(clamp,P,[0,-1,0,-63.6, 1,0,0,0, 0,0,1,213.7]));
  // front brackets v15 on the head's cable clamps: cup (0,-11.2) -> (12, ±50.6)
  z.add(placed(brR,P,[0,1,0,23.2, -1,0,0,-50.6, 0,0,1,204.1]));
  z.add(placed(brL,P,[0,1,0,23.2, -1,0,0,50.6, 0,0,1,204.1]));
  // adapter plate v7b under the frame, cups down: (px,py,pz) -> (-14.6-py, -px, 325-pz)
  z.add(placed(plate,P,[0,-1,0,-14.6, -1,0,0,0, 0,0,-1,325]));
  // carbon legs: front 77.9 mm, rear 94.3 mm, straight up into the plate's cups
  for(const[x,y,z0,len]of[[12,50.6,240.1,77.9],[12,-50.6,240.1,77.9],[-63.6,43,223.7,94.3],[-63.6,-43,223.7,94.3]]){
    const t=cyl(5,5,len,MAT.carbon,24);t.rotation.x=Math.PI/2;t.position.set(x,y,z0+len/2);z.add(t);}
  // tube rings on both ends of the front tubes
  for(const y of[50.6,-50.6])for(const z0 of[236,306]){z.add(placed(ring,P,[1,0,0,12, 0,1,0,y, 0,0,1,z0]));}
  // the quad: frame on the plate, battery strapped on top
  const quad=new THREE.Group();quad.rotation.x=Math.PI/2;quad.position.set(3.5,0,330.5);z.add(quad);
  frame(quad);
  for(let k=0;k<4;k++){const a=Math.PI/4+k*Math.PI/2;const pr=new THREE.Group();prop(pr);pr.position.set(Math.cos(a)*212,40,-Math.sin(a)*212);pr.rotation.y=k*.7;quad.add(pr);}
  const st=new THREE.Group();stack(st);st.scale.setScalar(.9);st.position.set(0,2,0);quad.add(st);
  const bw=new THREE.Group();bw.rotation.x=Math.PI/2;bw.position.set(3.5,0,381.5);battery(bw);z.add(bw);
  const mast=cyl(3,3,60,MAT.printed,16);mast.rotation.x=Math.PI/2;mast.position.set(-51.5,-35,390);z.add(mast);
  const gw=new THREE.Group();gw.rotation.x=Math.PI/2;gw.position.set(-51.5,-35,420);gps(gw);z.add(gw);
  const w=new THREE.Group();w.rotation.x=-Math.PI/2;w.add(z);return w;
}

/* ---------- a stage: renderer, studio light, soft floor shadow, orbit ---------- */
function shadowTex(){const c=document.createElement('canvas');c.width=c.height=256;const x=c.getContext('2d');
  const g=x.createRadialGradient(128,128,0,128,128,128);g.addColorStop(0,'rgba(0,0,0,.42)');g.addColorStop(.45,'rgba(0,0,0,.16)');g.addColorStop(1,'rgba(0,0,0,0)');
  x.fillStyle=g;x.fillRect(0,0,256,256);const t=new THREE.CanvasTexture(c);return t;}
const SHADOW=shadowTex();
function studio(renderer){
  renderer.outputEncoding=THREE.sRGBEncoding;renderer.toneMapping=THREE.ACESFilmicToneMapping;renderer.toneMappingExposure=.95;
  const scene=new THREE.Scene();
  if(THREE.RoomEnvironment){const pm=new THREE.PMREMGenerator(renderer);scene.environment=pm.fromScene(new THREE.RoomEnvironment(),.04).texture;pm.dispose();}
  scene.add(new THREE.HemisphereLight(0xffffff,0x8a8a80,THREE.RoomEnvironment?.35:1));
  const key=new THREE.DirectionalLight(0xffffff,THREE.RoomEnvironment?1.1:1.4);key.position.set(2,4,3);scene.add(key);
  const fill=new THREE.DirectionalLight(0xfff2e6,.4);fill.position.set(-3,1.5,-1);scene.add(fill);
  const sh=new THREE.Mesh(new THREE.PlaneGeometry(1,1),new THREE.MeshBasicMaterial({map:SHADOW,transparent:true,depthWrite:false,toneMapped:false}));
  sh.rotation.x=-Math.PI/2;scene.add(sh);
  return {scene,sh};
}
/* centre an object in a wrapper; remember its radius and floor */
function wrap(obj){const w=new THREE.Group();w.add(obj);w.updateMatrixWorld(true);
  const bb=new THREE.Box3().setFromObject(obj);const c=bb.getCenter(new THREE.Vector3());obj.position.sub(c);
  const s=bb.getSize(new THREE.Vector3());w.userData={r:s.length()/2,floor:-s.y/2,w:Math.max(s.x,s.z)};return w;}
function frameCam(cam,w,aspect,dir){const r=w.userData.r;const fov=cam.fov*Math.PI/180;
  let d=r/Math.sin(fov/2)*1.02;if(aspect<1)d/=Math.max(aspect,.55);
  const v=(dir||new THREE.Vector3(1,.55,1.3)).clone().normalize().multiplyScalar(d);
  cam.position.copy(v);cam.near=d/100;cam.far=d*10;cam.lookAt(0,0,0);cam.updateProjectionMatrix();return d;}

function makeStage(el,opts={}){
  const canvas=document.createElement('canvas');el.prepend(canvas);
  let renderer;try{renderer=new THREE.WebGLRenderer({canvas,antialias:true,alpha:true});}catch(e){const h=el.querySelector('.hint');if(h)h.textContent='3D viewer unavailable';return null;}
  renderer.setPixelRatio(Math.min(window.devicePixelRatio,2));renderer.setClearColor(0,0);
  const {scene,sh}=studio(renderer);
  const cam=new THREE.PerspectiveCamera(28,1,1,10000);
  const ctl=new THREE.OrbitControls(cam,canvas);ctl.enablePan=false;ctl.enableDamping=true;ctl.dampingFactor=.08;ctl.autoRotate=!reduce;ctl.autoRotateSpeed=opts.speed||1.2;
  let idle;canvas.addEventListener('pointerdown',()=>{ctl.autoRotate=false;clearTimeout(idle)});
  canvas.addEventListener('pointerup',()=>{clearTimeout(idle);if(!reduce)idle=setTimeout(()=>{ctl.autoRotate=true},5000)});
  let cur=null,visible=false;
  function show(w){if(cur)scene.remove(cur);cur=w;scene.add(w);
    sh.position.y=w.userData.floor-.5;sh.scale.setScalar(w.userData.w*1.5);
    const a=el.clientWidth/Math.max(el.clientHeight,1);const d=frameCam(cam,w,a,opts.dir);
    ctl.target.set(0,0,0);ctl.minDistance=d*.35;ctl.maxDistance=d*2.5;ctl.update();}
  new IntersectionObserver(es=>{visible=es[0].isIntersecting},{rootMargin:'120px'}).observe(el);
  (function loop(){requestAnimationFrame(loop);if(!visible)return;
    const w=el.clientWidth,h=el.clientHeight,pr=renderer.getPixelRatio();
    if(canvas.width!==Math.floor(w*pr)||canvas.height!==Math.floor(h*pr)){renderer.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix();}
    ctl.update();renderer.render(scene,cam);})();
  return {show,el,get current(){return cur}};
}

/* start a stage only when it comes near the screen */
function whenNear(el,fn){const io=new IntersectionObserver(es=>{if(es[0].isIntersecting){io.disconnect();fn();}},{rootMargin:'600px'});io.observe(el);}
function failed(el,e){const h=el.querySelector('.hint');if(h)h.textContent='Model failed to load';console.error(e);}

/* ---------- design section ---------- */
const cadA=document.getElementById('cadA'),cadB=document.getElementById('cadB');
if(cadA)whenNear(cadA,()=>{const s=makeStage(cadA,{dir:new THREE.Vector3(1.2,.5,1)});if(s)buildPupper().then(o=>s.show(wrap(o))).catch(e=>failed(cadA,e));});
if(cadB)whenNear(cadB,()=>{const s=makeStage(cadB,{dir:new THREE.Vector3(1.2,.75,1)});if(s)buildPupster().then(o=>s.show(wrap(o))).catch(e=>failed(cadB,e));});

return {upright,MAT,builders,wrap,makeStage,failed,studio,frameCam,buildPupper,whenNear};
})();

/* ---------- hardware ---------- */
const {upright,MAT,builders,wrap,makeStage,failed,studio,frameCam,buildPupper,whenNear}=api||{};
const P=[
 {g:'Robot',n:'Pupper quadruped',s:'The robot: twelve motors, a Raspberry Pi and a face screen, about 3.7 kg. Provided by CS123.',p:'',q:'×1',real:true,mk:buildPupper},
 {g:'Airframe',n:'Mark4 10" frame',s:'425 mm carbon X frame with a 30.5 mm stack mount (3TVol). Comes with plates, standoffs and screws.',p:'',q:'×1',u:'https://www.amazon.com/dp/B0GGMDRL9F',m:'frame'},
 {g:'Airframe',n:'3115 900KV motors',s:'Deeahdah PRO, 5 mm shaft, 19×19 mm mount. Four fly; we bought five to keep a spare.',p:'',q:'×4 used',u:'https://www.amazon.com/dp/B0FF4MKLWS',m:'motor'},
 {g:'Airframe',n:'10" tri-blade props',s:'HQProp MacroQuad 10×5×3, CW and CCW, 5 mm hole. Two packs for four props plus spares.',p:'',q:'×2 packs',u:'https://www.amazon.com/dp/B0GKQR9G2L',m:'prop'},
 {g:'Airframe',n:'Carbon tubes',s:'10×8×500 mm roll-wrapped carbon. The pack\'s two tubes are cut into the four mount legs.',p:'',q:'×1 pack',u:'https://www.amazon.com/dp/B0BWS25VCP',m:'tube'},
 {g:'Electronics',n:'F405 + 55A ESC',s:'Radiolink F405 flight controller on a Flycolor 55A 4-in-1 ESC. Runs ArduCopter 4.7.',p:'',q:'×1',u:'https://www.amazon.com/dp/B0FL2L4BWL',m:'stack'},
 {g:'Electronics',n:'M10 GPS + compass',s:'SEQURE M10-25Q with a QMC5883L compass, on UART5 and I2C.',p:'',q:'×1',u:'https://www.amazon.com/dp/B0D7Q27CT1',m:'gps'},
 {g:'Electronics',n:'FS-i6X + iA6B',s:'FlySky transmitter and receiver in S.BUS: the safety pilot\'s controls. Takes 4 AA batteries.',p:'',q:'×1',u:'https://www.amazon.com/dp/B0744DPPL8',m:'radio'},
 {g:'Power',n:'6S 5200 mAh LiPo',s:'OVONIC 100C with XT90, 140×55×43 mm, 732 g. About 5 minutes of flight per pack.',p:'',q:'×2',u:'https://www.amazon.com/dp/B0D2Y26G4Q',m:'battery'},
 {g:'Power',n:'C150 charger',s:'Haisito 1–6S balance charger, 150 W, about an hour per pack.',p:'',q:'×1',u:'https://www.amazon.com/dp/B0H6J7DZL2',m:'charger'},
 {g:'Printed mount',n:'Adapter plate v7b',s:'Screws under the quad\'s bottom plate with M3 arm screws 5 mm longer than stock; its four cups take the carbon legs.',p:'',q:'×1',real:'meshes/frame_adapter_plate_v7b.json'},
 {g:'Printed mount',n:'Front bracket v15',s:'Bolts through Pupper\'s own cable clamp on each side of the head with 2× M2.5×14; the cup holds a front leg. Left and right versions.',p:'',q:'×2 (L + R)',real:'meshes/front_bracket_L_v15.json'},
 {g:'Printed mount',n:'Rear clamp plate v8',s:'Replaces Pupper\'s two back clamps, reusing their 4× M2.5×8 screws; cable channels both sides and the rear leg sockets.',p:'',q:'×1',real:'meshes/rear_clamp_plate_v8.json'},
 {g:'Printed mount',n:'Tube ring',s:'A sleeve on each end of a front carbon leg so it sits snugly in its 16.45 mm cup.',p:'',q:'×2 per tube',real:'meshes/tube_ring.json'},
 {g:'Printed mount',n:'Prop guard',s:'For the first test flights. Prints as two halves (A with tree supports, B upside down), or one piece on a 280 mm bed.',p:'',q:'×4',real:'meshes/prop_guard_x4.json'},
 {g:'Printed mount',n:'Bambu PLA Basic',s:'All printed parts: Bambu Lab X1 Carbon, 0.4 mm nozzle, 0.20 mm layers, 4 walls, 40% gyroid.',p:'',q:'×1 spool',u:'https://www.amazon.com/dp/B0DNDQ4JFD',m:'spool'},
];
const tilesEl=document.getElementById('tiles');
const hwView=document.getElementById('hwView');
if(tilesEl&&hwView){
  const esc=t=>String(t).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const pad=n=>String(n).padStart(2,'0');
  tilesEl.innerHTML=`<div class="grid5">${P.map((x,i)=>`<button type="button" class="tile" data-i="${i}" aria-pressed="false" title="${esc(x.g)}"><span class="th" id="th${i}"><i>${pad(i+1)}</i></span><span class="tn">${esc(x.n)}</span><small>${esc(x.q)}</small>${x.real?'<small class="real">Real model</small>':''}</button>`).join('')}</div>`;
  const tiles=[...tilesEl.querySelectorAll('.tile')];
  const $=id=>document.getElementById(id);
  const objs={};
  function get(i){const x=P[i];if(!objs[i])objs[i]=(async()=>{let o;
      if(x.mk)o=await x.mk();else if(x.real)o=await upright(x.real,MAT.printed,1);else{o=new THREE.Group();builders[x.m](o);}
      return wrap(o);})();return objs[i];}
  let stage=null,want=0;
  function pick(i){const x=P[i];want=i;
    tiles.forEach(t=>t.setAttribute('aria-pressed',String(+t.dataset.i===i)));
    $('hwIdx').textContent=`${pad(i+1)} / ${P.length}`;$('hwCat').textContent=x.g;$('hwName').textContent=x.n;$('hwSpec').textContent=x.s;
    $('hwPrice').textContent=x.q;
    $('hwLink').innerHTML=x.real?'<span class="chip" style="background:#e6f3ea;color:#1f7a42">Real model file</span>':`<a class="chip" href="${esc(x.u)}">${x.u.includes('amazon.')?'Amazon listing':'Product page'} ↗</a>`;
    if(stage){$('hwHint').textContent='Loading…';get(i).then(w=>{if(want===i){stage.show(w);$('hwHint').textContent='Drag to turn';}}).catch(e=>{if(want===i)failed(hwView,e)});}
  }
  tiles.forEach(t=>t.addEventListener('click',()=>pick(+t.dataset.i)));
  pick(0);
  if(api)whenNear(hwView,()=>{stage=makeStage(hwView,{speed:1.5});if(!stage)return;pick(want);thumbs();});

  /* thumbnails: each part rendered once, off screen */
  async function thumbs(){
    let r;try{r=new THREE.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true});}catch(e){return;}
    r.setPixelRatio(1);r.setSize(240,240,false);r.setClearColor(0,0);
    const {scene,sh}=studio(r);const cam=new THREE.PerspectiveCamera(28,1,1,10000);
    for(let i=0;i<P.length;i++){
      let w;try{w=await get(i);}catch(e){continue;}
      const parent=w.parent;scene.add(w);
      sh.position.y=w.userData.floor-.5;sh.scale.setScalar(w.userData.w*1.5);
      frameCam(cam,w,1,new THREE.Vector3(1,.6,1.25));r.render(scene,cam);
      const img=new Image();img.alt='';img.src=r.domElement.toDataURL('image/png');
      const th=document.getElementById('th'+i);th.innerHTML='';th.appendChild(img);
      scene.remove(w);if(parent)parent.add(w);
      await new Promise(res=>setTimeout(res,30));
    }
    r.dispose();if(r.forceContextLoss)r.forceContextLoss();
  }
}
})();
