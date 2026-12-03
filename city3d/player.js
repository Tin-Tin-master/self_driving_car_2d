import { paintAtlas, routeForFrame, roadPoints } from './atlas.js';
import { CityGL, MeshBuilder } from './engine.js';
import { buildScenery } from './scenery.js';
import { buildMotion, prepareWheels } from './motion.js';

const byId = (id) => document.getElementById(id);
const canvas = byId('city-canvas');
const mini = byId('minimap');
const seek = byId('seek');
const rateOptions = [1, 2, 4];
const dynamicGeometry = new MeshBuilder();
const stateLabels = {
  driving: 'Ընթանում է', signal: 'Լուսացույցի մոտ', traffic: 'Զիջում է մեքենային',
  pedestrian: 'Զիջում է հետիոտնին', animal: 'Զիջում է կենդանուն',
  rerouting: 'Փոխում է երթուղին', arrived: 'Հասել է B կետին', no_route: 'Անցանելի ուղի չկա',
  following: 'Հետևում է դիմացի մեքենային', closure:'Առջևում փողոցը փակ է',
};
const eventLabels = {
  start: 'Երթի մեկնարկ', red_light: 'Առջևում լուսացույցն է', green_light: 'Կանաչ ազդանշան',
  traffic: 'Մեքենան հատում է ճանապարհը', pedestrian: 'Հետիոտնն անցնում է փողոցը',
  pedestrian_spawn: 'Հետիոտնը դուրս է եկել ճանապարհի եզր',
  pedestrian_detected: 'Տվիչը նկատեց հետիոտնին',
  pedestrian_stopped: 'Մեքենան կանգնեց անցման առջև',
  animal: 'Կենդանին դուրս է եկել փողոց', collapse: 'Շենք է փլվել',
  rerouted: 'Փակ փողոցը շրջանցելու նոր ուղի', resumed: 'Մեքենան շարունակում է երթը',
  arrived: 'Ժամանում B կետ', no_route: 'Ճանապարհը փակ է',
  following: 'Մեքենան հետևում է առջևից ընթացող մեքենային', signal: 'Մոտենում է լուսացույցին',
  driving: 'Շարունակում է երթը',
  pedestrian_yield:'Արգելակում է հետիոտնին զիջելու համար', pedestrian_clear:'Հետիոտնն անցավ փողոցը',
  animal_spawn:'Կենդանին հայտնվել է ճանապարհի եզրին', animal_detected:'Տվիչը տեսավ կենդանուն',
  animal_yield:'Դանդաղում է՝ կենդանուն ճանապարհ տալու համար', animal_stopped:'Մեքենան կանգնեց կենդանու առաջ',
  animal_clear:'Կենդանին ազատեց ճանապարհը', closure:'Փողոցը փակվեց',
};
const settings = new URLSearchParams(location.search);
const sceneChoices = [...byId('scenario').options].map((option) => option.value);
let seed = /^-?\d+$/.test(settings.get('seed') || '') ? settings.get('seed') : randomSeed();
let scenario = sceneChoices.includes(settings.get('scenario')) ? settings.get('scenario') : 'real';
let weather = settings.get('weather') === 'fog' ? 'fog' : 'clear';
const closureOptions=['detour','no_route','none'];
let closure=closureOptions.includes(settings.get('closure'))?settings.get('closure'):'detour';
const compactTable = window.matchMedia('(max-width: 820px)');
let view = settings.get('view') === 'overview' || (!settings.has('view') && scenario === 'real') ? 'overview' : 'chase';
let paused = settings.get('paused') === '1';
let rate = rateOptions.includes(Number(settings.get('rate'))) ? Number(settings.get('rate')) : 1;
let trip, gpu, scenery, live, damageKey = null;
let time = 0, duration = 0, previousStamp = null, cameraAngle = null;
let dirty = true, loading = false, requestId = 0, controller;
let lastMapUpdate = -Infinity, mapTexture = null, buildingBounds = [];
let availableWidth = 0, availableHeight = 0;
let driveMoments = {}, incidentMoments = {}, routeExtent=true;

function randomSeed() {
  const value = new Uint32Array(1);
  crypto.getRandomValues(value);
  return String(value[0] % 1000000);
}
function otherSeed(old) {
  let next = randomSeed();
  if (next === String(old)) next = String((Number(next) + 1) % 1000000);
  return next;
}
function clock(seconds) {
  const value = Math.max(0, Math.floor(seconds));
  return [Math.floor(value / 60), value % 60].map((x) => String(x).padStart(2, '0')).join(':');
}
function limit(value, lo, hi) { return Math.min(hi, Math.max(lo, value)); }
function turn(a, b) { return Math.atan2(Math.sin(b - a), Math.cos(b - a)); }
function mix(a, b, t) { return a + (b - a) * t; }
function showMessage(text = '') {
  byId('message').textContent = text;
  byId('message').hidden = !text;
}
function setText(id, text) {
  const el = byId(id);
  if (el.textContent !== String(text)) el.textContent = text;
}

function findSample(frames, at) {
  let lo = 0, hi = frames.length - 1;
  while (lo < hi) {
    const mid = Math.ceil((lo + hi) / 2);
    if (frames[mid].t <= at) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}
function frameAt(trip, at) {
  const i = findSample(trip.frames, at);
  const a = trip.frames[i], b = trip.frames[i + 1];
  if (!b || at <= a.t) return a;
  const part = limit((at - a.t) / (b.t - a.t), 0, 1);
  const nextById = new Map(b.actors.map((actor) => [actor.id, actor]));
  const actors = a.actors.map((actor) => {
    const next = nextById.get(actor.id);
    if (!next) return actor;
    return { ...actor, ...driveBetween(actor, next, part), x: mix(actor.x, next.x, part), z: mix(actor.z, next.z, part),
      heading: actor.heading + turn(actor.heading, next.heading) * part };
  });
  return { ...a, ...driveBetween(a,b,part), t: at, x: mix(a.x, b.x, part), z: mix(a.z, b.z, part),
    heading: a.heading + turn(a.heading, b.heading) * part, speed: mix(a.speed, b.speed, part),
    remaining:trip.physics ? mix(a.remaining,b.remaining,part) : a.remaining, actors };
}

function driveBetween(a,b,part) {
  if (!Number.isFinite(a.speedMps)) return;
  const values = {};
  if (a.wheelPhase && b.wheelPhase) values.wheelPhase = a.wheelPhase.map((value,i) => mix(value,b.wheelPhase[i],part));
  for (const key of ['speedMps','accelMps2','lateralAccelMps2','steerRad','yawRateRadS','stationM']) {
    if (Number.isFinite(a[key]) && Number.isFinite(b[key])) values[key] = mix(a[key],b[key],part);
  }
  if (a.leadId != null && a.leadId === b.leadId && Number.isFinite(a.gapM) && Number.isFinite(b.gapM)) {
    values.gapM = mix(a.gapM,b.gapM,part);
  }
  return values;
}

function setupDrivePanel() {
  const enabled = Boolean(trip?.physics);
  document.body.dataset.dynamics = String(enabled);
  byId('dynamics-panel').hidden = !enabled;
  setText('speed-unit',enabled ? 'կմ/ժ' : 'px/վ');
  setText('distance-unit',enabled ? 'մ' : 'px');
  driveMoments = {};
  if (!enabled) return;
  // Seek to observed motion. A lead-following deceleration is preferred when this trip has one.
  let maxTurn = .035, maxBrake = .3, followBrake = .3, followAt;
  for (const f of trip.frames) {
    if (f.speedMps < 1) continue;
    const turnSpeed = Math.abs(f.yawRateRadS);
    if (turnSpeed > maxTurn) { maxTurn = turnSpeed; driveMoments.turn = f.t; }
    const braking = -f.accelMps2;
    if (braking > maxBrake) { maxBrake = braking; driveMoments.brake = f.t; }
    if (f.state === 'following' && Number.isFinite(f.gapM) && braking > followBrake) {
      followAt = f.t; followBrake = braking;
    }
  }
  if (followAt !== undefined) driveMoments.brake = followAt;
  for (const btn of document.querySelectorAll('[data-drive-jump]')) {
    btn.disabled = driveMoments[btn.dataset.driveJump] === undefined;
  }
}

// Keep the chase camera on the street side of façades when the car takes tight turns.
function roofAt(x, z, bounds) {
  if (x < bounds.x0 || x > bounds.x1 || z < bounds.z0 || z > bounds.z1) return false;
  // Source building footprints can be concave.
  let inside=false;
  const corners=bounds.corners;
  for(let i=0,j=corners.length-1;i<corners.length;j=i++){
    const a=corners[i],b=corners[j];
    if((a[1]>z)!==(b[1]>z) && x<(b[0]-a[0])*(z-a[1])/(b[1]-a[1])+a[0])inside=!inside;
  }
  return inside;
}
function camera(scene, frame, dt) {
  if (view === 'overview') {
    const [x0,z0,x1,z1] = scene.bounds;
    const cx = (x0+x1)/2, cz = (z0+z1)/2;
    const w = x1-x0+64, h = z1-z0+64, far = Math.max(w,h)*1.85;
    const aspect = Math.max(.2, canvas.clientWidth / Math.max(1, canvas.clientHeight));
    return {eye:[cx,far,cz+far*.35], target:[cx,2,cz], up:[0,1,0],
      ortho:Math.max((w*.5+13)/aspect, h*.49+20), fov:55};
  }
  const current = frame.heading;
  if (cameraAngle === null) cameraAngle = current;
  else cameraAngle += turn(cameraAngle,current) * (1 - Math.exp(-7 * dt));
  const ux = Math.cos(cameraAngle), uz = Math.sin(cameraAngle);
  let distance = 47;
  for (let step = 9; step <= distance; step += 3) {
    const x = frame.x - ux * step, z = frame.z - uz * step;
    if (buildingBounds.some((roof) => roofAt(x,z,roof))) {
      distance = Math.max(10, step - 4);
      break;
    }
  }
  const height = 20 + (47-distance)*.11;
  return { eye:[frame.x-ux*distance,height,frame.z-uz*distance],
    target:[frame.x+ux*16,2.3,frame.z+uz*16], up:[0,1,0], ortho:null, fov:55 };
}

function updateMode() {
  const atlas = Boolean(trip?.scene.real && view === 'overview');
  byId('real-atlas').hidden = !atlas;
  byId('map-extent').hidden = !atlas;
  byId('map-extent').setAttribute('aria-pressed',String(routeExtent));
  setText('map-extent',routeExtent ? 'Ամբողջ տեղամասը' : 'Մոտեցնել երթուղին');
  document.body.dataset.atlas = String(atlas);

  document.querySelectorAll('[data-view]').forEach((button) => {
    button.setAttribute('aria-pressed', String(button.dataset.view === view));
  });
  document.querySelectorAll('[data-rate]').forEach((button) => {
    button.setAttribute('aria-pressed', String(Number(button.dataset.rate) === rate));
  });
  const stopped = paused || (trip && time >= duration);
  byId('play').dataset.play = String(!!stopped);
  byId('play').setAttribute('aria-label', stopped ? 'Շարունակել' : 'Դադար');
}
const weatherNames = {clear:'Պարզ', fog:'Մառախուղ'};
const measures = [
  {key:'range', label:'Տեսանելիության սահման', unit:'px', digits:0},
  {key:'detectedAt', label:'Հայտնաբերման պահ', unit:'վ', digits:2},
  {key:'detectedDistance', label:'Հայտնաբերման հեռավորություն', unit:'px', digits:1},
  {key:'detectedSpeed', label:'Արագությունը հայտնաբերելիս', unit:'px/վ', digits:1},
  {key:'stoppedAt', label:'Կանգի պահ', unit:'վ', digits:2},
  {key:'stopGap', label:'Առջևի բամպերից մինչև անցման գիծը', unit:'px', digits:1}
];

function perception(experiment, at) {
  const run = experiment.runs[experiment.weather];
  if (run.resumedAt != null && at >= run.resumedAt) return 'done';
  if (run.stoppedAt != null && at >= run.stoppedAt) return 'stopped';
  if (run.detectedAt != null && at >= run.detectedAt) return 'detected';
  if (run.spawnedAt != null && at >= run.spawnedAt) return 'searching';
  return 'waiting';
}

function comparison() {
  const exp = trip?.experiment;
  byId('experiment').hidden = byId('perception').hidden = !exp;
  byId('weather-switch').hidden = !exp && !trip?.scene.real;
  for (const button of document.querySelectorAll('[data-weather]')) {
    button.setAttribute('aria-pressed', String(button.dataset.weather === weather));
  }
  document.body.dataset.experiment = exp ? 'visibility' : '';
  if (!exp) return;
  const table = byId('comparison-table');
  const conditions = Object.keys(weatherNames);
  table.replaceChildren();
  function cell(row, tag, text, condition, scope) {
    const el = document.createElement(tag);
    if (scope) el.scope = scope;
    if (condition === weather) el.className = 'selected';
    el.textContent = text;
    row.appendChild(el);
    return el;
  }
  function metric(row, measure, condition) {
    const value = exp.runs[condition][measure.key];
    const el = cell(row, 'td', Number.isFinite(value) ? Number(value).toFixed(measure.digits) : '—', condition);
    if (Number.isFinite(value)) {
      const unit = document.createElement('span');
      unit.className = 'unit';
      unit.textContent = ' ' + measure.unit;
      el.appendChild(unit);
    }
  }
  const header = table.createTHead().insertRow();
  const body = table.createTBody();
  if (compactTable.matches) {
    cell(header,'th','Չափում',null,'col');
    for (const condition of conditions) cell(header,'th',weatherNames[condition],condition,'col');
    for (const measure of measures) {
      const row = body.insertRow();
      cell(row,'th',measure.label,null,'row');
      for (const condition of conditions) metric(row,measure,condition);
    }
  } else {
    cell(header,'th','Եղանակ',null,'col');
    for (const measure of measures) cell(header,'th',measure.label,null,'col');
    for (const condition of conditions) {
      const row = body.insertRow();
      cell(row,'th',weatherNames[condition],condition,'row');
      for (const measure of measures) metric(row,measure,condition);
    }
  }
  for (const button of document.querySelectorAll('[data-weather]')) {
    button.setAttribute('aria-pressed', String(button.dataset.weather === weather));
  }
  for (const button of document.querySelectorAll('[data-jump]')) {
    button.disabled = !Number.isFinite(exp.runs[weather][button.dataset.jump]);
  }
}

function setupAtlas() {
  const real = trip?.scene.real;
  document.body.dataset.real=String(Boolean(real));
  byId('map-attribution').hidden=byId('street-info').hidden=byId('incident-strip').hidden=!real;
  setText('city-title',real ? real.title : 'Քաղաքային երթ');
  setText('seed-label',real ? 'Երթ' : 'Քաղաք');
  setText('new-caption',real ? 'Նոր երթ' : 'Նոր քաղաք');
  setText('overview-name',real ? 'Քարտեզ' : 'Վերևից');
  byId('new').title=real ? 'Նույն քարտեզում նոր երթ (N)' : 'Նոր պատահական քաղաք (N)';
  incidentMoments={};
  byId('closure-choice').value=closure;
  if(!real)return;
  const source=byId('map-source'),lic=byId('map-license');
  source.textContent=real.attribution || 'Քարտեզի աղբյուր';
  source.href=real.sourceUrl;
  lic.hidden=!real.licenseUrl;
  if(real.licenseUrl){lic.href=real.licenseUrl;lic.textContent=real.licenseLabel ?? 'Լիցենզիա';}
  for(const [key,codes] of Object.entries({pedestrian:['pedestrian_yield','pedestrian_detected','pedestrian_spawn'],
    animal:['animal_yield','animal_detected','animal_spawn'],closure:['rerouted','collapse','no_route']})) {
    for(const code of codes){
      const event=trip.events.find(([,name])=>name===code);
      if(event){incidentMoments[key]=event[0];break;}
    }
  }
  for(const b of document.querySelectorAll('[data-incident]')) {
    b.disabled=!Number.isFinite(incidentMoments[b.dataset.incident]);
  }
}

for(const b of document.querySelectorAll('[data-incident]')){
  b.addEventListener('click',()=>{
    const at=incidentMoments[b.dataset.incident];
    if(!trip?.scene.real || loading || !Number.isFinite(at))return;
    paused=true;setTime(at);
  });
}

function lastEvent(events, at) {
  let lo = 0, hi = events.length - 1;
  while (lo < hi) {
    const mid = Math.ceil((lo + hi) / 2);
    if (events[mid][0] <= at) lo = mid;
    else hi = mid - 1;
  }
  return events[lo]?.[1] || 'start';
}
function telemetry(frame) {
  const physics = trip.physics;
  let state = stateLabels[frame.state] || frame.state;
  if (frame.state === 'signal') state = frame.speed < .5 ? 'Սպասում է կանաչին' : 'Դանդաղում է լուսացույցի մոտ';
  if (!physics && paused && frame.speed > .5 && frame.state === 'driving') state = 'Երթը դադարեցված է';
  setText('state', state);
  if(trip.scene.real) setText('current-street',frame.streetName || 'Անանուն փողոց');
  setText('speed', physics ? (3.6 * frame.speedMps).toFixed(1) : Math.round(frame.speed));
  const distanceUnit = physics?.worldUnitsPerMetre ?? 1;
  setText('remaining', frame.state === 'no_route' ? '—' : Math.round(frame.remaining / distanceUnit));
  if (physics) {
    const decimal = (value,places) => Math.abs(value) < .5 * 10**-places ? (0).toFixed(places) : value.toFixed(places);
    setText('longitudinal',decimal(frame.accelMps2,2));
    setText('lateral',decimal(frame.lateralAccelMps2,2));
    const angle = frame.steerRad * 180 / Math.PI;
    setText('steering',decimal(Math.abs(angle),1) + '°');
    setText('turn-side',Math.abs(angle) < .05 ? '' : (angle > 0 ? 'աջ' : 'ձախ'));
    const lead = frame.leadId == null ? null : frame.actors.find(car => car.id === frame.leadId);
    setText('lead-speed',lead ? (3.6 * lead.speedMps).toFixed(1) : '—');
    setText('lead-gap',Number.isFinite(frame.gapM) ? frame.gapM.toFixed(1) : '—');
    setText('headway',Number.isFinite(frame.gapM) && frame.speedMps > .1 ?
      (frame.gapM / frame.speedMps).toFixed(1) : '—');
  }
  setText('clock', clock(time));
  const evt=lastEvent(trip.events,time);
  setText('event', trip.scene.real && evt==='collapse' ? 'Փլատակները փակեցին փողոցը' : eventLabels[evt] || 'Երթի ընթացք');
  seek.value = time >= duration ? seek.max : String(time);
  const waiting = !['driving', 'arrived'].includes(frame.state);
  byId('state-box').style.setProperty('--signal',waiting ? '#ffca78' : '#8ee4bf');
  if (trip.experiment) {
    const phase = perception(trip.experiment, time);
    const text = {waiting:'Տվիչը դեռ չի նկատել հետիոտնին', searching:'Տվիչը դեռ չի նկատել հետիոտնին',
      detected:'Տվիչը նկատել է հետիոտնին', stopped:'Կանգնեց անցման առջև', done:'Անցումն ազատ է'};
    setText('perception',text[phase]);
  }
  updateMode();
}

function makeMini(scene, width, height) {
  const bg = document.createElement('canvas');
  bg.width = width; bg.height = height;
  const ctx = bg.getContext('2d');
  const [x0,z0,x1,z1] = scene.bounds;
  const pad = Math.min(width,height)*.075;
  const scale = Math.min((width-2*pad)/(x1-x0), (height-2*pad)/(z1-z0));
  const point = ([x,z]) => [width/2 + (x-(x0+x1)/2)*scale, height/2 + (z-(z0+z1)/2)*scale];
  ctx.fillStyle = '#263930';
  ctx.fillRect(0,0,width,height);
  ctx.fillStyle = '#385844';
  for (const lot of scene.lots) {
    if (lot.kind !== 'park' && lot.kind !== 'plaza') continue;
    ctx.beginPath();
    lot.corners.forEach((pos, i) => {
      const [x,y] = point(pos);
      if (i === 0) ctx.moveTo(x,y);
      else ctx.lineTo(x,y);
    });
    ctx.fill();
  }
  ctx.beginPath();
  if (scene.real) {
    for (const road of scene.real.roads) roadPoints(road,scene).forEach((pos,i) => {
      if (i === 0) ctx.moveTo(...point(pos)); else ctx.lineTo(...point(pos));
    });
  } else for (const [a,b] of scene.edges) {
    ctx.moveTo(...point(scene.nodes[a]));
    ctx.lineTo(...point(scene.nodes[b]));
  }
  ctx.strokeStyle = '#77877a';
  ctx.lineWidth = Math.max(1.2,scale*8);
  ctx.stroke();
  if (scene.crossing) {
    const [x,y] = point(scene.crossing.point);
    const [ux,uz] = scene.crossing.axis;
    const halfWidth = Math.max(3.5,scale*16);
    ctx.beginPath();
    ctx.moveTo(x-uz*halfWidth,y+ux*halfWidth);
    ctx.lineTo(x+uz*halfWidth,y-ux*halfWidth);
    ctx.lineWidth = Math.max(1.6,scale*4);
    ctx.strokeStyle = '#f7d79c';
    ctx.stroke();
  }
  return {bg,point};
}
function drawMini(scene, frame) {
  const ratio = Math.min(2,window.devicePixelRatio||1);
  const w = Math.round(mini.clientWidth*ratio), h = Math.round(mini.clientHeight*ratio);
  if (w < 2 || h < 2) return;
  if (!mapTexture || mini.width !== w || mini.height !== h) {
    mini.width=w; mini.height=h;
    mapTexture=makeMini(scene,w,h);
  }
  const ctx=mini.getContext('2d'), project=mapTexture.point;
  ctx.drawImage(mapTexture.bg,0,0);
  const car=project([frame.x,frame.z]);
  ctx.beginPath(); ctx.moveTo(...car);
  const currentRoute=routeForFrame(scene,frame);
  if (currentRoute) {
    for (const [s,x,z] of frame.state==='no_route'?[]:currentRoute) {
      if (s > frame.stationM) ctx.lineTo(...project([x,z]));
    }
  } else {
    for (const node of frame.path.slice(1)) ctx.lineTo(...project(scene.nodes[node]));
  }
  ctx.strokeStyle=frame.routeVersion>0?'#ffb16b':'#73f1bc'; ctx.lineWidth=1.8*ratio; ctx.stroke();
  for (const edge of frame.blocked) {
    const a=scene.nodes[edge.a], b=scene.nodes[edge.b];
    const [x,y]=project(edge.point??[(a[0]+b[0])/2,(a[1]+b[1])/2]), r=3*ratio;
    ctx.beginPath(); ctx.moveTo(x-r,y-r); ctx.lineTo(x+r,y+r);
    ctx.moveTo(x-r,y+r); ctx.lineTo(x+r,y-r);
    ctx.lineWidth=1.4*ratio; ctx.strokeStyle='#ff986c'; ctx.stroke();
  }
  function pin(pos,letter,color) {
    const [x,y]=project(pos),r=4.6*ratio;
    ctx.beginPath(); ctx.arc(x,y,r,0,Math.PI*2);
    ctx.fillStyle=color; ctx.fill(); ctx.strokeStyle='#192a24'; ctx.lineWidth=ratio; ctx.stroke();
    ctx.fillStyle='#22372c'; ctx.textAlign='center'; ctx.textBaseline='middle';
    ctx.font='bold '+ Math.max(7,7.5*ratio)+'px sans-serif'; ctx.fillText(letter,x,y+.35*ratio);
  }
  pin(scene.nodes[scene.start],'A','#89e6bd');
  pin(scene.nodes[scene.goal],'B','#ffce83');
  ctx.beginPath(); ctx.arc(...car,2.8*ratio,0,Math.PI*2);
  ctx.fillStyle='#f6fcf0';ctx.fill();ctx.strokeStyle='#164c3f';ctx.lineWidth=ratio;ctx.stroke();
}

function destroyMeshes() {
  if (gpu && scenery) gpu.dispose(scenery);
  if (gpu && live) gpu.dispose(live);
  scenery = live = null;
  damageKey = null;
}
function render(frameDelta) {
  const f = frameAt(trip,time);
  const atlas = Boolean(trip.scene.real && view === 'overview');
  if (!atlas) {
    const nextDamage = f.blocked.map((edge) => edge.roof).filter((roof) => roof !== null && roof !== undefined);
    const key = nextDamage.join(',');
    if (key !== damageKey) {
      if (scenery) gpu.dispose(scenery);
      scenery = gpu.upload(buildScenery(trip.scene, new Set(nextDamage)));
      damageKey = key;
    }
    const moving = buildMotion(trip.scene,f,view,dynamicGeometry,trip.physics);
    if (live) gpu.update(live,moving);
    else live = gpu.upload(moving);
    const lens = camera(trip.scene,f,frameDelta);
    if ((trip.experiment?.weather === 'fog' || (trip.scene.real && weather === 'fog')) && view === 'chase') {
      lens.atmosphere = {origin:[f.x,f.z], range:trip.experiment?.runs.fog.range ?? trip.sightRangeM*trip.physics.worldUnitsPerMetre};
    }
    gpu.draw(scenery,live,lens);
  }
  // The small map and readouts are limited to ten refreshes/second during play.
  if (dirty || Math.abs(time-lastMapUpdate) >= .1 || time >= duration) {
    if (atlas) paintAtlas(byId('real-atlas'),trip.scene,f,routeExtent); else drawMini(trip.scene,f);
    telemetry(f);
    lastMapUpdate = time;
  }
  dirty = false;
  if (document.body.dataset.ready !== 'true') {
    document.body.dataset.ready = 'true';
    showMessage();
  }
}

function tick(stamp) {
  const dt = previousStamp === null ? 0 : limit((stamp-previousStamp)/1000,0,.15);
  previousStamp = stamp;
  if (!document.hidden && trip && gpu && !loading) {
    const resized = canvas.clientWidth !== availableWidth || canvas.clientHeight !== availableHeight;
    availableWidth = canvas.clientWidth; availableHeight = canvas.clientHeight;
    if (resized) dirty = true;
    const active = !paused && time < duration;
    if (active) time = Math.min(duration,time+rate*dt);
    if (active || dirty) {
      try { render(dt); }
      catch (error) {
        console.error(error);
        showMessage('Չհաջողվեց նկարել քաղաքը։ Թարմացրու էջը և նորից փորձիր։');
        document.body.dataset.ready = 'error';
        gpu = null;
      }
    }
  }
  requestAnimationFrame(tick);
}

function writeAddress() {
  const url = new URL(location.href);
  url.searchParams.set('seed',seed);
  url.searchParams.set('scenario',scenario);
  if (scenario === 'visibility' || scenario === 'real') url.searchParams.set('weather',weather);
  else url.searchParams.delete('weather');
  if (scenario==='real' && closure!=='detour')url.searchParams.set('closure',closure);
  else url.searchParams.delete('closure');
  if (view === 'overview' || scenario === 'real') url.searchParams.set('view',view);
  else url.searchParams.delete('view');
  url.searchParams.delete('t');
  url.searchParams.delete('paused');
  history.replaceState(null,'',url);
}
async function loadTrip(nextSeed, nextScenario, {at=0, initial=false, nextWeather=weather, nextClosure=closure, keepPlayback=false}={}) {
  if (!gpu) return;
  const generation = ++requestId;
  if (controller) controller.abort();
  controller = new AbortController();
  loading = true;
  document.body.dataset.ready='loading';
  showMessage('Քաղաքը բեռնվում է…');
  byId('scenario').value = nextScenario;
  try {
    const url = new URL('/api/trip', location.origin);
    url.searchParams.set('seed',nextSeed); url.searchParams.set('scenario',nextScenario);
    if (nextScenario === 'visibility' || nextScenario === 'real') url.searchParams.set('weather',nextWeather);
    if(nextScenario==='real')url.searchParams.set('closure',nextClosure);
    const response = await fetch(url,{signal:controller.signal});
    if (!response.ok) throw Error('Trip HTTP '+response.status);
    const next = await response.json();
    if (generation !== requestId) return;
    if (!next.frames?.length || !next.scene?.nodes?.length) throw Error('Incomplete city data');
    if ((nextScenario === 'dynamics' || nextScenario === 'real') && (!next.physics || !Number.isFinite(next.frames[0].speedMps))) {
      throw Error('Vehicle telemetry unavailable');
    }
    prepareWheels(next);
    destroyMeshes();
    if (!initial && nextScenario==='real' && scenario!=='real') view='overview';
    if(!keepPlayback)routeExtent=true;
    trip=next; seed=nextSeed; scenario=nextScenario;
    duration=next.frames[next.frames.length-1].t;
    time=limit(Number.isFinite(at)?at:0,0,duration);
    if (next.experiment) weather = next.experiment.weather;
    if (next.scene.real) {weather = next.weather || nextWeather; closure=nextClosure;}
    if (!initial) {
      if (!keepPlayback) paused = false;
      writeAddress();
    }
    setupDrivePanel();
    setupAtlas();
    comparison();
    cameraAngle=null; mapTexture=null;
    const footprints=trip.scene.real ? trip.scene.real.buildings.filter(b=>b.kind!=='roof').map(b=>b.points) : trip.scene.roofs.map(r=>r.corners);
    buildingBounds=footprints.filter(r=>r.length>=3).map(corners => {
      const xs=corners.map((p)=>p[0]), zs=corners.map((p)=>p[1]);
      return {corners,x0:Math.min(...xs),x1:Math.max(...xs),z0:Math.min(...zs),z1:Math.max(...zs)};
    });
    setText('seed',seed); byId('seed').title=seed;
    setText('end-clock',clock(duration));
    // All slider positions are exact multiples of its step, including the end.
    seek.max = String(Math.ceil(duration * 100) / 100);
    previousStamp=null; lastMapUpdate=-Infinity; dirty=true;
    loading=false;
    updateMode();
  } catch(error) {
    if (generation !== requestId) return;
    console.error(error);
    trip=null; loading=false; setupDrivePanel(); setupAtlas(); comparison();
    document.body.dataset.ready='error';
    showMessage('Քարտեզը չբեռնվեց։ Ստուգիր, որ տերմինալում ծրագիրը դեռ աշխատում է, և սեղմիր «Նոր քաղաք»։');
  }
}
function setTime(at) {
  if (!trip || loading) return;
  time=limit(at,0,duration);cameraAngle=null;dirty=true;
  updateMode();
}
function togglePlay() {
  if (!trip || loading) return;
  if (time >= duration) {setTime(0);paused=false;} else paused=!paused;
  previousStamp=null;dirty=true;updateMode();
}
function toggleView(mode) {
  view=mode;cameraAngle=null;dirty=true;updateMode();
}
function changeRate(n) {
  if (!rateOptions.includes(n)) return;
  rate=n;updateMode();
}
for (const btn of document.querySelectorAll('[data-weather]')) {
  btn.addEventListener('click', () => {
    if ((trip?.experiment || trip?.scene.real) && (btn.dataset.weather !== weather || loading)) {
      loadTrip(seed,scenario,{at:time,nextWeather:btn.dataset.weather,keepPlayback:true});
    }
  });
}
for (const btn of document.querySelectorAll('[data-jump]')) {
  btn.addEventListener('click', () => {
    if (trip?.experiment && !loading) {
      const at = trip.experiment.runs[weather][btn.dataset.jump];
      if (!Number.isFinite(at)) return;
      paused = true;
      setTime(at);
    }
  });
}
for (const btn of document.querySelectorAll('[data-drive-jump]')) {
  btn.addEventListener('click', () => {
    const at = driveMoments[btn.dataset.driveJump];
    if (!trip?.physics || loading || !Number.isFinite(at)) return;
    paused = true;
    setTime(at);
  });
}
compactTable.addEventListener('change',comparison);
byId('closure-choice').addEventListener('change',e=>{
  if(trip?.scene.real && closureOptions.includes(e.target.value))loadTrip(seed,scenario,{nextClosure:e.target.value});
});
byId('map-extent').addEventListener('click',()=>{
  if(!trip?.scene.real||view!=='overview')return;
  routeExtent=!routeExtent;dirty=true;updateMode();
});
byId('play').addEventListener('click',togglePlay);
byId('replay').addEventListener('click',()=>{setTime(0);paused=false;previousStamp=null;updateMode();});
byId('new').addEventListener('click',()=>loadTrip(otherSeed(seed),scenario));
byId('scenario').addEventListener('change',(e)=>loadTrip(seed,e.target.value));
seek.addEventListener('input',()=>setTime(Number(seek.value)));
document.querySelectorAll('[data-view]').forEach((btn)=>btn.addEventListener('click',()=>toggleView(btn.dataset.view)));
document.querySelectorAll('[data-rate]').forEach((btn)=>btn.addEventListener('click',()=>changeRate(Number(btn.dataset.rate))));
document.addEventListener('keydown',(e)=>{
  if (e.altKey || e.ctrlKey || e.metaKey || e.repeat || e.target.matches('select,input,textarea,[contenteditable="true"]')) return;
  if (e.code==='Space' && !e.target.closest('button')) { e.preventDefault();togglePlay(); }
  else if (e.code==='KeyR') {setTime(0);paused=false;previousStamp=null;updateMode();}
  else if (e.code==='KeyN') loadTrip(otherSeed(seed),scenario);
  else if (e.code==='KeyV') toggleView(view==='chase'?'overview':'chase');
  else if (e.key==='+' || e.key==='=') changeRate(rateOptions[Math.min(2,rateOptions.indexOf(rate)+1)]);
  else if (e.key==='-') changeRate(rateOptions[Math.max(0,rateOptions.indexOf(rate)-1)]);
});
window.addEventListener('resize',()=>{dirty=true;});
document.addEventListener('visibilitychange',()=>{previousStamp=null;dirty=true;});
canvas.addEventListener('webglcontextlost',(e)=>{
  e.preventDefault(); gpu=null; scenery=live=null; damageKey=null;
  document.body.dataset.ready='lost';
  showMessage('Գրաֆիկական կապն ընդհատվել է։ Սպասում ենք վերականգնմանը։');
});
canvas.addEventListener('webglcontextrestored',()=>{
  try { gpu=new CityGL(canvas);dirty=true;previousStamp=null; }
  catch(error) { console.error(error); showMessage('3D տեսքը վերականգնելու համար թարմացրու էջը։'); }
});
window.cityTripState = () => {
  const frame = trip ? frameAt(trip,time) : null;
  return {seed,scenario,time,duration,view,paused,rate,ready:document.body.dataset.ready,
    state:frame?.state, x:frame?.x, z:frame?.z, heading:frame?.heading,
    weather:trip?.scene.real ? weather : trip?.experiment?.weather, street:frame?.streetName, routeVersion:frame?.routeVersion, closure:trip?.scene.real?closure:null, perception:trip?.experiment ? perception(trip.experiment,time) : null,
    speed:frame?.speed, remaining:frame?.remaining, blocked:frame?.blocked?.length,
    speedMps:frame?.speedMps, accelMps2:frame?.accelMps2, steerRad:frame?.steerRad, gapM:frame?.gapM,
    yawRateRadS:frame?.yawRateRadS, lateralAccelMps2:frame?.lateralAccelMps2};
};
try {
  gpu = new CityGL(canvas);
  updateMode();
  loadTrip(seed, scenario, {at:Number(settings.get('t')), initial:true});
  requestAnimationFrame(tick);
} catch (error) {
  console.error(error);
  document.body.dataset.ready='error';
  showMessage('Բրաուզերին անհրաժեշտ է WebGL։ Կարող ես միացնել գրաֆիկական արագացումը կամ բացել էջը մեկ այլ բրաուզերով։');
}
