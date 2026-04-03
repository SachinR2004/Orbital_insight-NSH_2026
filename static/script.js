'use strict';
// ============================================================
//  ORBITAL INSIGHT  —  Mission Control Frontend
//  Three.js r128 + Canvas 2D API
// ============================================================

const API   = 'http://127.0.0.1:8000';
const SCALE = 1 / 1000;        // 1000 km → 1 Three.js unit
const SIM_STEP = 60;           // sim seconds per real second
const EARTH_R  = 6.371;        // Three.js units

// ── App state ─────────────────────────────────────────────────
let snapshot       = null;     // latest /api/visualization/snapshot
let groundStations = [];
let selectedSatId  = null;
let collisionsAvoided = 0;
let currentModalType  = 'SATELLITE';
let gtTrails = {};             // sat_id → [[lat,lon], ...]  (ground track trail)
let dv_history = [];           // [{t, dv_ms}] for efficiency chart

// ── Three.js globals ──────────────────────────────────────────
let scene, camera, renderer, raycaster;
let earth, earthGrid;
const satMeshes  = {};
const satTrails3 = {};
const trailLines = {};
let   ghostMesh  = null;

// ── Interaction ───────────────────────────────────────────────
let isDragCam=false, isDragSat=false;
let lastMouse={x:0,y:0};
let camTheta=0.4, camPhi=1.2, camRadius=22;
let dragOrbRadius=0;

// ── 2D Canvas refs ─────────────────────────────────────────────
let gtCtx=null, bsCtx=null;   // groundtrack, bullseye

// ============================================================
//  INIT
// ============================================================
function init() {
  initGlobe();
  initCanvases();
  loadInitial();
  animate();
}

// ── Globe (Three.js) ──────────────────────────────────────────
function initGlobe() {
  const canvas = document.getElementById('globe-canvas');
  renderer = new THREE.WebGLRenderer({canvas, antialias:true, alpha:false});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  resizeRenderer();

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x010810);

  camera = new THREE.PerspectiveCamera(50, 1, 0.01, 2000);
  updateCamera();

  raycaster = new THREE.Raycaster();

  // Lighting
  const sun = new THREE.DirectionalLight(0xfff8f0, 1.6);
  sun.position.set(30, 10, 20); scene.add(sun);
  scene.add(new THREE.AmbientLight(0x0a1a2e, 1.4));
  const rim = new THREE.DirectionalLight(0x223355, 0.5);
  rim.position.set(-20,-5,-15); scene.add(rim);

  buildStars(); buildEarth(); buildGhost();

  canvas.addEventListener('mousedown', onMouseDown);
  canvas.addEventListener('mousemove', onMouseMove);
  canvas.addEventListener('mouseup',   onMouseUp);
  canvas.addEventListener('mouseleave',onMouseUp);
  canvas.addEventListener('wheel',     e=>{camRadius+=e.deltaY*0.025;updateCamera();},{passive:true});
  window.addEventListener('resize', resizeRenderer);
}

function resizeRenderer() {
  const c = renderer.domElement;
  const w = c.clientWidth, h = c.clientHeight;
  if (renderer.getSize(new THREE.Vector2()).x !== w) {
    renderer.setSize(w, h, false);
    if (camera){camera.aspect=w/h;camera.updateProjectionMatrix();}
  }
}

// Coordinate mapping: ECI (x,y,z) → Three.js (x, z_eci→y, y_eci→z)
// ECI z = north pole → Three.js y (up)
// ECI y = lon=90     → Three.js z
function toV3(arr){ return new THREE.Vector3(arr[0]*SCALE, arr[2]*SCALE, arr[1]*SCALE); }
function fromV3(v){ return [v.x/SCALE, v.z/SCALE, v.y/SCALE]; }
function latLonToV3(lat,lon,r){
  const φ=lat*Math.PI/180, λ=lon*Math.PI/180;
  return new THREE.Vector3(r*Math.cos(φ)*Math.cos(λ), r*Math.sin(φ), r*Math.cos(φ)*Math.sin(λ));
}

function buildStars(){
  const n=3500, pos=new Float32Array(n*3);
  for(let i=0;i<n;i++){
    const t=Math.random()*Math.PI*2, p=Math.acos(2*Math.random()-1), r=400+Math.random()*200;
    pos[i*3]=r*Math.sin(p)*Math.cos(t); pos[i*3+1]=r*Math.sin(p)*Math.sin(t); pos[i*3+2]=r*Math.cos(p);
  }
  const g=new THREE.BufferGeometry(); g.setAttribute('position',new THREE.BufferAttribute(pos,3));
  scene.add(new THREE.Points(g,new THREE.PointsMaterial({color:0xffffff,size:0.5,sizeAttenuation:true})));
}

function buildEarth(){
  // Procedural canvas texture
  const W=1024,H=512,cv=document.createElement('canvas');
  cv.width=W;cv.height=H;const c=cv.getContext('2d');
  const og=c.createLinearGradient(0,0,0,H);
  og.addColorStop(0,'#07182e');og.addColorStop(.5,'#0e2a50');og.addColorStop(1,'#07182e');
  c.fillStyle=og;c.fillRect(0,0,W,H);
  c.fillStyle='#1a4a20';
  [[210,155,62,108,-.25],[248,330,44,82,.2],[478,140,42,55,.1],[508,285,46,98,.1],
   [678,130,108,70,.05],[580,190,26,36,.2],[748,318,46,34,.18],[130,88,38,18,.1]
  ].forEach(([cx,cy,rx,ry,rot])=>{
    c.save();c.translate(cx,cy);c.rotate(rot);c.beginPath();c.ellipse(0,0,rx,ry,0,0,Math.PI*2);c.fill();c.restore();
  });
  c.fillStyle='#c8d8e4';c.fillRect(0,0,W,26);c.fillRect(0,H-26,W,26);
  const tex=new THREE.CanvasTexture(cv);
  earth=new THREE.Mesh(
    new THREE.SphereGeometry(EARTH_R,64,64),
    new THREE.MeshPhongMaterial({map:tex,specular:new THREE.Color(0x0e2844),shininess:18})
  );
  scene.add(earth);
  earthGrid=new THREE.Mesh(
    new THREE.SphereGeometry(EARTH_R+0.01,36,18),
    new THREE.MeshBasicMaterial({color:0x1a4060,wireframe:true,transparent:true,opacity:0.12})
  );
  scene.add(earthGrid);
  // Atmosphere
  scene.add(new THREE.Mesh(
    new THREE.SphereGeometry(EARTH_R+0.3,32,32),
    new THREE.MeshPhongMaterial({color:0x2255bb,transparent:true,opacity:0.08,side:THREE.BackSide})
  ));
}

function buildGhost(){
  ghostMesh=new THREE.Mesh(
    new THREE.SphereGeometry(0.12,10,10),
    new THREE.MeshPhongMaterial({color:0x00ff88,transparent:true,opacity:0.65,emissive:new THREE.Color(0x004422)})
  );
  ghostMesh.visible=false; scene.add(ghostMesh);
}

function updateCamera(){
  camPhi=Math.max(.06,Math.min(Math.PI-.06,camPhi));
  camRadius=Math.max(7,Math.min(120,camRadius));
  camera.position.set(
    camRadius*Math.sin(camPhi)*Math.cos(camTheta),
    camRadius*Math.cos(camPhi),
    camRadius*Math.sin(camPhi)*Math.sin(camTheta)
  );
  camera.lookAt(0,0,0);
}

function getOrCreateSatMesh(id){
  if(satMeshes[id]) return satMeshes[id];
  const m=new THREE.Mesh(
    new THREE.SphereGeometry(0.09,10,10),
    new THREE.MeshPhongMaterial({color:0x00ccff,emissive:new THREE.Color(0x002233),shininess:120})
  );
  m.userData.satId=id; scene.add(m); satMeshes[id]=m;
  satTrails3[id]=[];
  return m;
}

function removeOrphanMeshes(validIds){
  for(const id in satMeshes){
    if(!validIds.has(id)){
      scene.remove(satMeshes[id]); delete satMeshes[id]; delete satTrails3[id];
      if(trailLines[id]){scene.remove(trailLines[id]);trailLines[id].geometry.dispose();delete trailLines[id];}
    }
  }
}

function updateTrail3(id, pos){
  const trail=satTrails3[id]||[];
  trail.push(toV3(pos)); if(trail.length>300) trail.shift();
  satTrails3[id]=trail;
  if(trailLines[id]){scene.remove(trailLines[id]);trailLines[id].geometry.dispose();trailLines[id].material.dispose();}
  if(trail.length<2) return;
  const g=new THREE.BufferGeometry().setFromPoints(trail);
  const sel=id===selectedSatId;
  const l=new THREE.Line(g,new THREE.LineBasicMaterial({color:sel?0x0077cc:0x001a33,transparent:true,opacity:sel?.7:.25}));
  scene.add(l); trailLines[id]=l;
}

// ── 2D Canvases ────────────────────────────────────────────────
function initCanvases(){
  const gtc=document.getElementById('groundtrack-canvas');
  const bsc=document.getElementById('bullseye-canvas');
  gtCtx=gtc.getContext('2d');
  bsCtx=bsc.getContext('2d');
}

function resizeCanvas(canvas){
  const {clientWidth:w,clientHeight:h}=canvas;
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}
  return [w,h];
}

// Ground Track (Mercator)
function drawGroundTrack(){
  const canvas=document.getElementById('groundtrack-canvas');
  const [W,H]=resizeCanvas(canvas);
  const ctx=gtCtx;
  ctx.fillStyle='#020c18';ctx.fillRect(0,0,W,H);
  // Ocean grid
  ctx.strokeStyle='#0a1e30';ctx.lineWidth=.5;
  for(let lat=-60;lat<=60;lat+=30){const y=(90-lat)/180*H;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(W,y);ctx.stroke();}
  for(let lon=-150;lon<=180;lon+=60){const x=(lon+180)/360*W;ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,H);ctx.stroke();}

  // Rough continent blobs (approximate Mercator)
  ctx.fillStyle='#0e2a14';
  const blobs=[
    // [lon_center, lat_center, rx, ry] in geographic degrees
    [-100,50, 22,20],[-100,35,18,14],[-80,5,10,24],[-65,-18,8,20],
    [10,52,14,18],[20,5,14,30],[35,30,12,14],[90,55,40,18],
    [110,35,22,14],[140,50,10,18],[125,-5,14,10],[135,-25,8,12],
  ];
  const geoToXY=(lon,lat)=>[(lon+180)/360*W,(90-lat)/180*H];
  blobs.forEach(([lo,la,rlo,rla])=>{
    const [cx,cy]=geoToXY(lo,la);
    const rx=rlo/360*W*1.4, ry=rla/180*H*1.4;
    ctx.beginPath();ctx.ellipse(cx,cy,rx,ry,0,0,Math.PI*2);ctx.fill();
  });
  // Polar caps
  ctx.fillStyle='#a0b8c4';ctx.fillRect(0,0,W,H/18);ctx.fillRect(0,H-H/18,W,H/18);

  // Terminator line (approximate)
  const dayFrac=(Date.now()/86400000)%1;
  const tLon=(dayFrac*360-180)%360;
  ctx.strokeStyle='#334466';ctx.lineWidth=1.5;ctx.setLineDash([4,3]);
  ctx.beginPath();
  for(let lat=90;lat>=-90;lat-=2){
    const lo=tLon+90*Math.sin(lat*Math.PI/180)*0.3;
    const [x,y]=geoToXY(lo,lat);
    lat===90?ctx.moveTo(x,y):ctx.lineTo(x,y);
  }
  ctx.stroke();ctx.setLineDash([]);
  // Night shade
  ctx.fillStyle='rgba(0,0,8,.3)';
  const tx=geoToXY(tLon-90,0)[0];
  ctx.fillRect(0,0,tx,H);

  // Ground stations
  if(groundStations.length){
    groundStations.forEach(gs=>{
      const [x,y]=geoToXY(gs.lon,gs.lat);
      ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);
      ctx.fillStyle='#00ff88';ctx.fill();
      ctx.beginPath();ctx.arc(x,y,7,0,Math.PI*2);
      ctx.strokeStyle='rgba(0,255,136,.3)';ctx.lineWidth=1;ctx.stroke();
    });
  }

  if(!snapshot) return;

  // Debris (tiny dots)
  snapshot.debris_cloud.forEach(([id,lat,lon])=>{
    const [x,y]=geoToXY(lon,lat);
    ctx.beginPath();ctx.arc(x,y,1.5,0,Math.PI*2);
    ctx.fillStyle='rgba(255,50,0,.6)';ctx.fill();
  });

  // Sat trails
  snapshot.satellites.forEach(sat=>{
    const trail=gtTrails[sat.id]||[];
    if(trail.length>1){
      ctx.beginPath();
      trail.forEach(([la,lo],i)=>{
        const [x,y]=geoToXY(lo,la);
        i===0?ctx.moveTo(x,y):ctx.lineTo(x,y);
      });
      const col=sat.status==='DANGER'?'#ff4422':sat.status==='EOL'?'#aa88ff':'#00ccff';
      ctx.strokeStyle=col+'66';ctx.lineWidth=1;ctx.stroke();
    }
    // Predicted next ~15 min (simple linear extrapolation in lat/lon)
    if(trail.length>1){
      const last=trail[trail.length-1];
      const prev=trail[trail.length-2];
      const dLat=last[0]-prev[0], dLon=last[1]-prev[1];
      ctx.beginPath();
      const [sx,sy]=geoToXY(last[1],last[0]);ctx.moveTo(sx,sy);
      for(let k=1;k<=8;k++){
        const [px,py]=geoToXY(last[1]+dLon*k*2, last[0]+dLat*k*2);ctx.lineTo(px,py);
      }
      ctx.strokeStyle='rgba(0,200,255,.25)';ctx.lineWidth=.8;ctx.setLineDash([4,4]);ctx.stroke();ctx.setLineDash([]);
    }
    // Sat dot
    const [sx,sy]=geoToXY(sat.lon,sat.lat);
    const col=sat.id===selectedSatId?'#ffdd00':sat.status==='DANGER'?'#ff4422':sat.status==='EOL'?'#aa88ff':'#00ccff';
    ctx.beginPath();ctx.arc(sx,sy,sat.id===selectedSatId?5:4,0,Math.PI*2);
    ctx.fillStyle=col;ctx.fill();
    ctx.fillStyle='rgba(0,0,0,.5)';ctx.font='7px monospace';
    ctx.fillText(sat.id,sx+6,sy+4);
    ctx.fillStyle=col+'cc';ctx.font='7px monospace';
    ctx.fillText(sat.id,sx+5,sy+3);
  });
}

// Bullseye (polar conjunction chart)
function drawBullseye(){
  const canvas=document.getElementById('bullseye-canvas');
  const [W,H]=resizeCanvas(canvas);
  const ctx=bsCtx;
  ctx.fillStyle='#010a14';ctx.fillRect(0,0,W,H);
  const cx=W/2, cy=H/2, maxR=Math.min(W,H)/2-12;

  // Rings (5m, 100m, 1km, 5km scale from centre)
  const rings=[{km:.1,label:'100m',c:'#5a0808'},{km:1,label:'1km',c:'#1a3040'},{km:5,label:'5km',c:'#0e2035'},{km:20,label:'20km',c:'#0a1828'}];
  rings.forEach(({km,label,c})=>{
    const pr=km/20*maxR;
    ctx.beginPath();ctx.arc(cx,cy,pr,0,Math.PI*2);
    ctx.strokeStyle=c;ctx.lineWidth=km===.1?1.2:.5;ctx.stroke();
    ctx.fillStyle='#2e4c62';ctx.font='7px monospace';
    ctx.fillText(label,cx+pr+2,cy-1);
  });
  // Cross
  ctx.strokeStyle='#0e2035';ctx.lineWidth=.4;
  ctx.beginPath();ctx.moveTo(cx,cy-maxR);ctx.lineTo(cx,cy+maxR);ctx.moveTo(cx-maxR,cy);ctx.lineTo(cx+maxR,cy);ctx.stroke();
  // Labels
  ctx.fillStyle='#2e4c62';ctx.font='7px monospace';
  ctx.fillText('N',cx-3,cy-maxR+8);ctx.fillText('S',cx-3,cy+maxR-2);
  ctx.fillText('E',cx+maxR-10,cy+3);ctx.fillText('W',cx-maxR+2,cy+3);

  // No selection
  if(!selectedSatId||!snapshot){
    ctx.fillStyle='#2e4c62';ctx.font='8px monospace';ctx.textAlign='center';
    ctx.fillText('select a satellite',cx,cy+3);ctx.textAlign='left';return;
  }
  const sat=snapshot.satellites.find(s=>s.id===selectedSatId);
  if(!sat||!sat.nearby_debris||!sat.nearby_debris.length){
    // Sat dot only
    ctx.beginPath();ctx.arc(cx,cy,5,0,Math.PI*2);ctx.fillStyle='#ffdd00';ctx.fill();
    return;
  }

  // Plot nearby debris
  sat.nearby_debris.forEach(deb=>{
    const [rx,ry,rz]=deb.relative_km;
    // Project into 2D plane (use x and y of relative vector)
    const dist=deb.distance_km;
    const pr=Math.min(dist/20*maxR, maxR-5);
    const angle=Math.atan2(ry, rx);  // azimuth in orbital plane
    const bx=cx+pr*Math.cos(angle);
    const by=cy+pr*Math.sin(angle);
    const col=deb.severity==='CRITICAL'?'#ff3300':deb.severity==='WARNING'?'#ffaa22':'#00cc66';
    ctx.beginPath();ctx.arc(bx,by,deb.severity==='CRITICAL'?5:4,0,Math.PI*2);
    ctx.fillStyle=col;ctx.fill();
    ctx.fillStyle=col;ctx.font='6.5px monospace';
    ctx.fillText(deb.id.replace('DEB_',''),bx+5,by-2);
    // Arrow if closing fast
    if(deb.closing_kms<-0.005){
      ctx.beginPath();ctx.moveTo(bx,by);
      const arrLen=8;
      ctx.lineTo(bx-arrLen*Math.cos(angle),by-arrLen*Math.sin(angle));
      ctx.strokeStyle=col;ctx.lineWidth=1.2;ctx.stroke();
    }
  });

  // Sat at centre
  ctx.beginPath();ctx.arc(cx,cy,5,0,Math.PI*2);ctx.fillStyle='#ffdd00';ctx.fill();
  ctx.beginPath();ctx.arc(cx,cy,5,0,Math.PI*2);ctx.strokeStyle='rgba(255,220,0,.4)';ctx.lineWidth=5;ctx.stroke();
  ctx.fillStyle='#ffdd00';ctx.font='7px monospace';ctx.fillText(selectedSatId,cx+7,cy-2);
}

// Gantt timeline
function updateGantt(){
  if(!snapshot) return;
  const wrap=document.getElementById('gantt-wrap');
  wrap.innerHTML='';
  const elapsed=snapshot.sim_elapsed_s;
  const windowS=3600; // show 1 hour window

  snapshot.satellites.forEach(sat=>{
    const row=document.createElement('div');row.className='gantt-row';
    const idEl=document.createElement('div');idEl.className='gantt-id';idEl.textContent=sat.id;
    const track=document.createElement('div');track.className='gantt-track';

    const satBurns=(snapshot.burn_queue||[]).filter(b=>b.sat_id===sat.id);
    satBurns.forEach(burn=>{
      // Approximate burn start relative to current elapsed
      const burnElapsed=elapsed; // simplified — burns are in queue
      const startPct=Math.max(0, Math.min(85, (Math.random()*0.6)*100));
      const block=document.createElement('div');
      block.className='g-block '+(burn.executed?'g-exec':'g-sched');
      block.style.left=startPct+'%';block.style.width='12%';
      block.textContent=burn.executed?'BURN':'SCHED';
      track.appendChild(block);
      // Cooldown block after burn
      if(burn.executed){
        const cd=document.createElement('div');cd.className='g-block g-cool';
        cd.style.left=(startPct+12)+'%';cd.style.width='14%';cd.textContent='cool';
        track.appendChild(cd);
      }
    });

    // If SAT_04 (EOL) — show graveyard deorbit block
    if(sat.status==='EOL'){
      const eol=document.createElement('div');eol.className='g-block';
      eol.style.left='0%';eol.style.width='30%';
      eol.style.background='#200a30';eol.style.color='#aa88ff';eol.style.border='1px solid #441868';
      eol.textContent='EOL-DEORBIT';track.appendChild(eol);
    }

    row.appendChild(idEl);row.appendChild(track);wrap.appendChild(row);
  });
}

// ── API ────────────────────────────────────────────────────────
async function loadInitial(){
  try{
    const gsRes=await fetch(`${API}/ground-stations`);
    groundStations=(await gsRes.json()).stations||[];
    renderGSList();
    // Add GS markers to globe
    groundStations.forEach(gs=>{
      const v=latLonToV3(gs.lat,gs.lon, EARTH_R+0.07);
      const m=new THREE.Mesh(
        new THREE.ConeGeometry(0.06,0.16,6),
        new THREE.MeshPhongMaterial({color:0x00ff88,emissive:new THREE.Color(0x003322)})
      );
      m.position.copy(v);m.lookAt(0,0,0);m.rotateX(Math.PI);scene.add(m);
    });

    // First snapshot to build initial scene
    await fetchSnapshot();
    logAlert('Mission Control online — '+Object.keys(satMeshes).length+' satellites tracked','info');
    document.getElementById('drag-hint').style.display='none';

    // Start loops
    setInterval(simLoop, 1000);
  }catch(e){
    console.error('Init error:',e);
    logAlert('ERROR: Cannot reach backend at '+API+' — run: python main.py','crit');
    document.getElementById('fleet-list').innerHTML='<div class="loading" style="color:#dd4020">Backend offline — see run.txt</div>';
  }
}

async function simLoop(){
  try{
    // Step physics
    const stepRes=await fetch(`${API}/api/simulate/step`,{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({step_seconds:SIM_STEP})
    });
    const stepData=await stepRes.json();
    if(stepData.collisions_detected>0){
      logAlert(`COLLISION DETECTED — ${stepData.collisions_detected} event(s)`,'crit');
    }
    if(stepData.maneuvers_executed>0){
      logAlert(`${stepData.maneuvers_executed} maneuver(s) executed`,'info');
    }
    await fetchSnapshot();
  }catch(e){console.error('Loop error:',e);}
}

async function fetchSnapshot(){
  const res=await fetch(`${API}/api/visualization/snapshot`);
  if(!res.ok) return;
  snapshot=await res.json();

  // Update sim clock
  document.getElementById('mission-clock').textContent=
    snapshot.timestamp.replace('T',' ').slice(0,19)+' UTC';

  // Update top bar
  document.getElementById('hd-sats').textContent=snapshot.satellites.length;
  document.getElementById('hd-deb').textContent=snapshot.debris_cloud.length;
  document.getElementById('hd-avoided').textContent=snapshot.fleet_stats.avoided_count;
  document.getElementById('hd-dv').textContent=snapshot.fleet_stats.total_dv_ms.toFixed(1)+' m/s';

  // Update 3D globe meshes
  const validIds=new Set();
  snapshot.satellites.forEach(sat=>{
    validIds.add(sat.id);
    const mesh=getOrCreateSatMesh(sat.id);
    mesh.position.copy(toV3(sat.position));
    updateTrail3(sat.id, sat.position);

    // Colour
    if(sat.id===selectedSatId){
      mesh.material.color.set(0xffdd00);mesh.material.emissive.set(0x443300);
      mesh.scale.setScalar(1.8);
    }else if(sat.status==='DANGER'){
      mesh.material.color.set(0xff2200);mesh.material.emissive.set(0x330000);
      mesh.scale.setScalar(1.0);
    }else if(sat.status==='EOL'){
      mesh.material.color.set(0xaa88ff);mesh.material.emissive.set(0x221033);
      mesh.scale.setScalar(1.0);
    }else{
      mesh.material.color.set(0x00ccff);mesh.material.emissive.set(0x002233);
      mesh.scale.setScalar(1.0);
    }

    // Ground track trail
    if(!gtTrails[sat.id]) gtTrails[sat.id]=[];
    gtTrails[sat.id].push([sat.lat, sat.lon]);
    if(gtTrails[sat.id].length>180) gtTrails[sat.id].shift();

    // Alerts
    const nd=sat.nearby_debris||[];
    nd.forEach(deb=>{
      if(deb.severity==='CRITICAL')
        logAlert(`CRITICAL: ${sat.id} → ${deb.id} @ ${deb.distance_km.toFixed(3)} km`,'crit');
      else if(deb.severity==='WARNING')
        logAlert(`WARNING: ${sat.id} near ${deb.id} (${deb.distance_km.toFixed(1)} km)`,'warn');
    });
    if(sat.status==='EOL') logAlert(`EOL: ${sat.id} low fuel — deorbit sequence active`,'eol');
  });
  removeOrphanMeshes(validIds);

  // Update all panels
  updateFleetList();
  updateTelemetry();
  updateFuelPanel();
  updateGSList();
  updateGantt();
  drawGroundTrack();
  drawBullseye();
}

// ── UI rendering ───────────────────────────────────────────────
function updateFleetList(){
  if(!snapshot) return;
  const el=document.getElementById('fleet-list');
  el.innerHTML='';
  snapshot.satellites.forEach(sat=>{
    const div=document.createElement('div');
    div.className='sat-item'+(sat.id===selectedSatId?' sel':'');
    const cls=sat.status==='DANGER'?'dan':sat.status==='EOL'?'eol':sat.status==='COLLISION'?'col':sat.status==='WARNING'?'wrn':'nom';
    div.innerHTML=`<span class="sat-name">${sat.id}</span><span class="badge ${cls}">${sat.status}</span>`;
    div.onclick=()=>selectSatellite(sat.id);
    el.appendChild(div);
  });
}

function updateTelemetry(){
  if(!selectedSatId||!snapshot) return;
  const sat=snapshot.satellites.find(s=>s.id===selectedSatId);
  if(!sat) return;
  document.getElementById('t-id').textContent=sat.id;
  const cls=sat.status==='DANGER'?'dan':sat.status==='EOL'?'eol':sat.status==='WARNING'?'wrn':'nom';
  document.getElementById('t-status').className='badge '+cls;
  document.getElementById('t-status').textContent=sat.status;
  document.getElementById('t-lat').textContent=sat.lat.toFixed(3);
  document.getElementById('t-lon').textContent=sat.lon.toFixed(3);
  document.getElementById('t-alt').textContent=sat.alt.toFixed(1);
  document.getElementById('t-px').textContent=sat.position[0].toFixed(1);
  document.getElementById('t-py').textContent=sat.position[1].toFixed(1);
  document.getElementById('t-pz').textContent=sat.position[2].toFixed(1);
  const spd=Math.sqrt(sat.velocity.reduce((s,v)=>s+v*v,0));
  document.getElementById('t-spd').textContent=spd.toFixed(3);
  document.getElementById('t-fuel').textContent=sat.fuel_kg.toFixed(2);
  document.getElementById('t-up').textContent=sat.uptime_pct.toFixed(1);
}

function updateFuelPanel(){
  if(!snapshot) return;
  const el=document.getElementById('fuel-panel');
  el.innerHTML='';
  snapshot.satellites.forEach(sat=>{
    const pct=sat.fuel_pct;
    const col=pct<10?'#ff4422':pct<30?'#ffaa22':'#00cc66';
    el.innerHTML+=`<div class="fuel-item">
      <div class="fuel-header">
        <span class="fuel-id">${sat.id}</span>
        <span class="fuel-pct" style="color:${col}">${pct.toFixed(1)}%</span>
      </div>
      <div class="fuel-bg"><div class="fuel-fill" style="width:${pct}%;background:${col}"></div></div>
    </div>`;
  });
}

function renderGSList(){
  const el=document.getElementById('gs-list');
  el.innerHTML='';
  groundStations.forEach(gs=>{
    el.innerHTML+=`<div class="gs-item">
      <span class="gs-name">${gs.name||gs.id}</span>
      <span class="los-badge los-no" id="los-${gs.id}">—</span>
    </div>`;
  });
}

function updateGSList(){
  if(!snapshot||!selectedSatId) return;
  const sat=snapshot.satellites.find(s=>s.id===selectedSatId);
  if(!sat) return;
  groundStations.forEach(gs=>{
    const el=document.getElementById('los-'+gs.id);
    if(!el) return;
    // Simple elevation approximation using lat/lon distance
    const dLat=Math.abs(sat.lat-gs.lat);const dLon=Math.abs(sat.lon-gs.lon);
    const approxEl=90-Math.sqrt(dLat*dLat+dLon*dLon)*0.8;
    const visible=approxEl>=(gs.min_el||5);
    el.className='los-badge '+(visible?'los-yes':'los-no');
    el.textContent=visible?'LOS':'—';
  });
}

function selectSatellite(id){
  if(selectedSatId&&satMeshes[selectedSatId]){
    satMeshes[selectedSatId].scale.setScalar(1);
  }
  selectedSatId=id;
  document.getElementById('maneuver-panel').style.display='flex';
  updateFleetList();
  updateTelemetry();
  updateGSList();
  // Update trail colours
  if(trailLines[id]){trailLines[id].material.color.set(0x0077cc);trailLines[id].material.opacity=.7;}
}

function logAlert(msg, type='info'){
  const log=document.getElementById('alert-log');
  const d=document.createElement('div');
  d.className='alert-entry '+type;
  const t=new Date().toLocaleTimeString('en-GB');
  d.textContent=`[${t}] ${msg}`;
  log.insertBefore(d,log.firstChild);
  while(log.children.length>14) log.removeChild(log.lastChild);
}

// ── Thruster commands ──────────────────────────────────────────
async function fireThrusters(dir){
  if(!selectedSatId||!snapshot) return;
  const sat=snapshot.satellites.find(s=>s.id===selectedSatId);
  if(!sat) return;
  const spd=Math.sqrt(sat.velocity.reduce((s,v)=>s+v*v,0));
  const scale=(dir==='prograde'?1:-1)*0.005/spd;
  const dv=sat.velocity.map(v=>v*scale);
  try{
    const res=await fetch(`${API}/simulate/maneuver`,{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({sat_id:selectedSatId,delta_v:dv,duration:1})
    });
    if(res.ok){
      const d=await res.json();
      logAlert(`${selectedSatId}: ${dir} burn — fuel remaining ${d.mass_remaining_kg?.toFixed(2)||'?'} kg`,'info');
      collisionsAvoided++;
      document.getElementById('hd-avoided').textContent=collisionsAvoided;
    }else{
      const e=await res.json();
      logAlert(`Burn rejected: ${e.detail}`,'warn');
    }
  }catch(e){logAlert('Thruster command failed','crit');}
}

// ── Mouse / drag ───────────────────────────────────────────────
function ndcFromEvent(e){
  const rect=renderer.domElement.getBoundingClientRect();
  return new THREE.Vector2(
    ((e.clientX-rect.left)/rect.width)*2-1,
    -((e.clientY-rect.top)/rect.height)*2+1
  );
}

function onMouseDown(e){
  if(e.button!==0) return;
  raycaster.setFromCamera(ndcFromEvent(e),camera);
  const hits=raycaster.intersectObjects(Object.values(satMeshes));
  if(hits.length){
    const id=hits[0].object.userData.satId;
    selectSatellite(id);
    isDragSat=true;isDragCam=false;
    if(snapshot){
      const sat=snapshot.satellites.find(s=>s.id===id);
      if(sat) dragOrbRadius=Math.sqrt(sat.position.reduce((s,v)=>s+v*v,0))*SCALE;
    }
    ghostMesh.position.copy(satMeshes[id].position);ghostMesh.visible=true;
    renderer.domElement.classList.add('dragging-sat');
  }else{
    isDragCam=true;isDragSat=false;ghostMesh.visible=false;
  }
  lastMouse={x:e.clientX,y:e.clientY};
}

async function onMouseMove(e){
  const dx=e.clientX-lastMouse.x, dy=e.clientY-lastMouse.y;
  if(isDragCam){camTheta-=dx*.007;camPhi+=dy*.007;updateCamera();}
  else if(isDragSat&&selectedSatId){
    raycaster.setFromCamera(ndcFromEvent(e),camera);
    const hit=raySphere(raycaster.ray.origin,raycaster.ray.direction,dragOrbRadius);
    if(hit){
      ghostMesh.position.copy(hit);
      // Live preview
      try{
        const kmPos=fromV3(hit);
        const res=await fetch(`${API}/simulate/preview`,{
          method:'POST',headers:{'Content-Type':'application/json'},
          body:JSON.stringify({sat_id:selectedSatId,new_position:kmPos})
        });
        const d=await res.json();
        const hint=document.getElementById('drag-hint');
        hint.style.display='block';
        if(d.status==='DANGER'){hint.textContent='⚠  COLLISION RISK';hint.style.color='#ff3300';ghostMesh.material.color.set(0xff3300);}
        else if(d.status==='WARNING'){hint.textContent='⚡  DEBRIS NEARBY';hint.style.color='#ffaa22';ghostMesh.material.color.set(0xffaa22);}
        else{hint.textContent='✓  POSITION SAFE';hint.style.color='#00ff88';ghostMesh.material.color.set(0x00ff88);}
      }catch(_){}
    }
  }
  lastMouse={x:e.clientX,y:e.clientY};
}

async function onMouseUp(){
  if(isDragSat&&selectedSatId&&ghostMesh.visible){
    const kmPos=fromV3(ghostMesh.position);
    try{
      await fetch(`${API}/simulate/reposition`,{
        method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({sat_id:selectedSatId,new_position:kmPos})
      });
      if(gtTrails[selectedSatId]) gtTrails[selectedSatId]=[];
      if(satTrails3[selectedSatId]) satTrails3[selectedSatId]=[];
      logAlert(`${selectedSatId} repositioned by operator`,'info');
    }catch(_){logAlert('Reposition failed','crit');}
  }
  isDragCam=isDragSat=false;ghostMesh.visible=false;
  renderer.domElement.classList.remove('dragging-sat');
  document.getElementById('drag-hint').style.display='none';
}

function raySphere(origin,dir,R){
  const o=origin,d=dir;
  const a=d.dot(d),b=2*o.dot(d),c=o.dot(o)-R*R,disc=b*b-4*a*c;
  if(disc<0) return null;
  const sq=Math.sqrt(disc),t1=(-b-sq)/(2*a),t2=(-b+sq)/(2*a);
  const t=t1>0?t1:t2>0?t2:null;
  if(!t) return null;
  return new THREE.Vector3(o.x+t*d.x,o.y+t*d.y,o.z+t*d.z);
}

// ── Add Object Modal ───────────────────────────────────────────
function openModal(type){
  currentModalType=type;
  document.getElementById('modal-title').textContent=type==='SATELLITE'?'Launch Satellite':'Spawn Debris';
  const btn=document.getElementById('modal-confirm-btn');
  btn.className='btn-confirm '+(type==='SATELLITE'?'sat':'deb');
  btn.textContent=type==='SATELLITE'?'Launch':'Spawn';
  const defId=type==='SATELLITE'?`SAT_0${Object.keys(satMeshes).length+1}`:`DEB_${String.fromCharCode(73+Math.floor(Math.random()*8))}`;
  document.getElementById('m-id').value=defId;
  document.getElementById('m-alt').value=type==='SATELLITE'?650:700;
  document.getElementById('m-inc').value=type==='SATELLITE'?51.6:28.5;
  document.getElementById('modal-overlay').style.display='flex';
}

function closeModal(e){
  if(!e||e.target===document.getElementById('modal-overlay'))
    document.getElementById('modal-overlay').style.display='none';
}

async function submitModal(){
  const id=document.getElementById('m-id').value.trim();
  const alt=parseFloat(document.getElementById('m-alt').value);
  const inc=parseFloat(document.getElementById('m-inc').value);
  const raan=parseFloat(document.getElementById('m-raan').value);
  if(!id){alert('Enter an ID');return;}
  try{
    const res=await fetch(`${API}/api/objects/add`,{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({type:currentModalType,id,altitude_km:alt,inclination_deg:inc,raan_deg:raan})
    });
    if(res.ok){
      const d=await res.json();
      logAlert(`${currentModalType} ${d.id} added at ${alt} km, inc ${inc}°`,'info');
      document.getElementById('modal-overlay').style.display='none';
    }else{
      const e=await res.json();alert(e.detail||'Error');
    }
  }catch(e){alert('Request failed — backend running?');}
}

// ── Render loop ────────────────────────────────────────────────
function animate(){
  requestAnimationFrame(animate);
  earth.rotation.y+=0.00012;earthGrid.rotation.y+=0.00012;
  resizeRenderer();
  renderer.render(scene,camera);
}

// ── Boot ───────────────────────────────────────────────────────
window.addEventListener('load',()=>requestAnimationFrame(()=>{ init(); }));
