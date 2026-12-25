'use strict';
const $ = id => document.getElementById(id);
const say = (id, text) => { if ($(id).textContent !== text) $(id).textContent = text; };
const buttons = [...document.querySelectorAll('[data-key]')];
const held = new Set();
const driveStateTimeoutMs = 500; // Leave time for transit before the server's 600 ms limit.
const randomId = () => [...crypto.getRandomValues(new Uint32Array(4))].join('-');
const id = randomId(); // 手动遥控序号和身份只在本次页面内有效。
let state = {}, connected = false, busy = false, seq = 0, received = 0;
let errorText = '', errorUntil = 0, stopping = 0, ignoreThrough = 0;
const mapName = () => 'map_' + new Date().toLocaleString('sv-SE').replace(/[-:]/g,'').replace(' ','_');
$('name').value = mapName();

const spinKeys = new Set(['KeyQ','KeyE']);
const controls = new Set(buttons.map(b => b.dataset.key));
function setupSpeeds(limits) {
  for (const key of ['linear','angular']) {
    const input = $(key);
    const {min,max,step,initial} = limits[key];
    Object.assign(input, {min,max,step,value:initial,disabled:false});
    const display = () => say(key+'Value',input.valueAsNumber.toFixed(2));
    input.oninput = display;
    // After a mouse/touch adjustment, arrow keys should drive again.
    input.onpointerup = () => input.blur();
    display();
  }
}

function warn(message) {
  errorText = message;
  errorUntil = performance.now() + 4500;
  update();
}

async function post(path, data = {}, keepalive = false) {
  const response = await fetch(path, {
    method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(data),
    keepalive, signal:AbortSignal.timeout(1800)
  });
  if (!response.ok) throw new Error((await response.json()).error || '请求失败');
  return response;
}

function showKeys() {
  for (const b of buttons) b.classList.toggle('held', held.has(b.dataset.key));
}

function halt(force = false) {
  if (!force && !held.size) return;
  held.clear();
  showKeys();
  ++seq;
  ++stopping;
  if (force) rememberGoal('');
  post('/drive', {x:0,z:0,manual:!force,id}, true).catch(() => warn('停车请求未确认，请检查连接')).finally(() => {
    ignoreThrough = state.stamp || 0;
    --stopping;
  });
}

function drive() {
  if (!held.size) return;
  if (!connected || !state.online || performance.now()-received > driveStateTimeoutMs || document.hidden) {
    halt();
    return;
  }
  if (stopping || state.stamp <= ignoreThrough) return;
  const spin = held.has('KeyQ') - held.has('KeyE');
  const x = spin ? 0 : held.has('ArrowUp') - held.has('ArrowDown');
  const z = spin || (held.has('ArrowLeft') - held.has('ArrowRight'));
  const linear = $('linear').valueAsNumber;
  const angular = $('angular').valueAsNumber;
  if (!x && !z) return halt();
  const command = ++seq;
  post('/drive', {x,z,linear,angular,id,stamp:state.stamp,seq:command}).catch(e => {
    if (command === seq) {
      halt();
      warn(e.message);
    }
  });
}

function press(key) {
  if ($('library').open || $('networkDialog').open) return;
  if (state.switching || state.nav?.localization?.active || state.nav?.localization?.waiting || state.nav?.busy || picking || busy || state.stopping) return;
  if (!connected || !state.online || held.has(key) || document.hidden) return;
  // A spin replaces the previous direction; releasing it never resumes forward motion.
  if (held.has('KeyQ') || held.has('KeyE')) {
    if (spinKeys.has(key)) halt();
    return;
  }
  if (spinKeys.has(key)) held.clear();
  held.add(key);
  showKeys();
  drive();
}
function release(key) {
  if (!held.has(key)) return;
  if (held.size === 1) return halt();
  held.delete(key);
  showKeys();
  drive();
}

window.addEventListener('keydown', e => {
  if ($('library').open || $('networkDialog').open) return;
  if (e.code === 'Space' || e.code === 'Escape') {
    e.preventDefault();
    if (!e.repeat) { clearPick(); halt(true); update(); draw(); }
  } else if (controls.has(e.code) && !e.altKey && !e.metaKey && !e.ctrlKey &&
             !e.target.matches('input,select') && !e.isComposing) {
    e.preventDefault();
    if (!e.repeat) press(e.code);
  }
});
window.addEventListener('keyup', e => release(e.code));
for (const event of ['blur','pagehide']) window.addEventListener(event, () => halt());
document.addEventListener('visibilitychange', () => { if (document.hidden) halt(); });
$('name').onfocus = () => halt();
$('brake').onclick = () => { clearPick(); halt(true); };
for (const b of buttons) {
  b.onpointerdown = e => {
    if (e.button !== 0) return;
    e.preventDefault();
    $('name').blur();
    b.setPointerCapture(e.pointerId);
    press(b.dataset.key);
  };
  b.onpointerup = b.onlostpointercapture = () => release(b.dataset.key);
  b.onpointercancel = () => halt();
  b.oncontextmenu = e => e.preventDefault();
}
setInterval(drive, 90);

async function action(path, body) {
  if (busy) return;
  halt();
  busy = true;
  errorUntil = 0;
  update();
  try {
    await post(path, body);
    if (path === '/save') $('name').blur();
  } catch (e) { warn(e.message); }
  finally { busy = false; }
}
$('toggle').onclick = () => state.mapping ? action('/stop') :
  action('/start', {mapping_mode:$('mappingMode').value});
document.querySelector('form').onsubmit = e => {
  e.preventDefault();
  action('/save', {name:$('name').value.trim()});
};

function badge(el, on, text) {
  say(el,text);
  $(el).classList.toggle('live', !!on);
}
function update() {
  const s = state, online = connected && s.online;
  const nav = s.nav || {};
  const navPhase = updateNavigation(nav, online);
  $('network').disabled = !connected || busy || !!nav.busy;
  $('manage').disabled = s.switching || !connected || busy || loadingMaps || !!nav.busy || !!s.saving || !!s.stopping;
  if ($('library').open) mapLibrary.update();
  $('planLegend').hidden = !nav.map;
  const locating = nav.localization?.active || nav.localization?.waiting;
  const locked = locating || s.switching || nav.busy || !!picking || s.stopping;
  badge('connection',connected,connected ? '已连接':'连接中断');
  badge('base',online,online ? '底盘在线':'底盘离线');
  badge('laser',connected && s.scan,connected && s.scan ? '雷达在线':s.mapping || nav.map ? '等待雷达':'雷达关闭');
  const phase = !connected ? '正在重连' : s.switching ? '正在切换网络' : s.stopping ? '正在停止' : navPhase ? navPhase : !s.mapping ?
    (s.grid ? '已停止 · 最后画面':'待机') : !s.scan ? '等待雷达' : !s.ready ?
    (s.grid ? '等待地图更新':'等待首帧地图') : s.pose ? '建图中':'等待定位';
  badge('phase',connected && (s.ready || nav.ready),phase);
  say('hint', navPhase || s.mapping || !connected ? phase : '等待开始建图');
  say('detail', !connected ? '请检查小车网络和网页服务' : navPhase ? (nav.map ? '正在加载定位和导航服务' : '选择地图后点击「启动导航」') : !s.mapping ?
    '点击「开始建图」启动雷达' : s.scan ? '正在构建占据栅格地图' : '正在启动 YDLIDAR');
  $('toggle').disabled = s.switching || busy || !connected || (!online && !s.mapping) || s.stopping || !!s.saving;
  $('mappingMode').disabled = $('toggle').disabled || !!s.mapping;
  if (s.mapping) $('mappingMode').value = s.mapping_mode;
  $('toggle').classList.toggle('stop', !!s.mapping);
  say('toggle',s.stopping ? '正在停止…' : s.mapping ? '停止建图' : '开始建图');
  $('save').disabled = busy || !connected || !s.ready || !!s.saving;
  say('save',s.saving ? '保存中…' : '保存地图');
  $('note').hidden = !s.mapping;
  $('saved').hidden = !s.saved;
  say('saved',s.saved ? '上次保存 · ' + s.saved : '');
  const message = performance.now()<errorUntil ? errorText : !connected && (goalId || nav.busy) ?
    "正在重连，小车可能仍在行驶，请确认现场情况。" : s.issue;
  $('issue').hidden = !message;
  say('issue',message || '');
  for (const b of buttons) b.disabled = !online || !!locked;
  for (const key of ['linear','angular']) $(key).disabled = !!nav.busy;
  say('controlHint',locating ? '定位期间请保持小车静止' : nav.busy ? '导航由 Nav2 控制，空格或 ■ 取消目标' : '方向键移动，Q / E 原地左右转');
  $('stopHint').hidden = !!nav.busy;
  say('motion',!online ? '未就绪' : locating ? '定位中' : nav.busy ? '自动导航中' : picking ? '地图选点中' : held.size ? '控制中' : '方向键可用');
  for (const key of ['v','w']) say(key,online ? s[key].toFixed(2) : '—');
  const pose = connected && s.pose;
  say('px',pose ? pose[0].toFixed(2) : '—');
  say('py',pose ? pose[1].toFixed(2) : '—');
  say('deg',pose ? (pose[2]*180/Math.PI).toFixed(1) : '—');
  say('resolution',s.grid ? +s.grid.res.toFixed(4)+' m/格' : '— m/格');
}

// 旋转只影响当前视图。建图、导航和地图预览都不修改地图原点或 TF。
function rotationTools(id, redraw) {
  const group = $(id);
  group.append($('rotationTools').content.cloneNode(true));
  const [left, reset, right] = group.children;
  const view = {
    degrees: 0,
    set(degrees) {
      this.degrees = ((Math.round(degrees) % 360 + 540) % 360) - 180;
      reset.textContent = this.degrees+'°';
    },
    rotate(delta) {
      this.set(this.degrees+delta);
      redraw();
    }
  };
  left.onclick = () => view.rotate(-15);
  right.onclick = () => view.rotate(15);
  reset.onclick = () => view.rotate(-view.degrees);
  return view;
}

function rotatedSize(w,h,radians) {
  const a = Math.abs(Math.cos(radians)), b = Math.abs(Math.sin(radians));
  return [a*w+b*h, b*w+a*h];
}

const canvas = document.querySelector('canvas'), c = canvas.getContext('2d');
const view = rotationTools('viewRotation', draw);
let width, height, ppm, cx, cy, autoFit = true, drag, raster, loading = false, trail = [];

// 绘制和选点共用同一变换。屏幕 Y 轴朝下，地图 Y 轴朝上。
function mapTransform() {
  return new DOMMatrix().translate(width/2,height/2).rotate(view.degrees)
    .scale(ppm,-ppm).translate(-cx,-cy);
}
function mapPoint(x,y) {
  return mapTransform().inverse().transformPoint({x,y});
}

function draw() {
  const dpr = window.devicePixelRatio || 1;
  width = canvas.clientWidth;
  height = canvas.clientHeight;
  if (!width || !height) return;
  if (canvas.width !== Math.round(width*dpr) || canvas.height !== Math.round(height*dpr)) {
    canvas.width = Math.round(width*dpr);
    canvas.height = Math.round(height*dpr);
  }
  c.setTransform(dpr,0,0,dpr,0,0);
  c.clearRect(0,0,width,height);
  if (autoFit) {
    const g = state.grid;
    cx = cy = 0;
    ppm = 56;
    if (g) {
      const a = Math.cos(g.yaw), b = Math.sin(g.yaw), w = g.width*g.res, h = g.height*g.res;
      cx = g.x + (a*w-b*h)/2;
      cy = g.y + (b*w+a*h)/2;
      const [bw,bh] = rotatedSize(w,h,g.yaw-view.degrees*Math.PI/180);
      ppm = .88*Math.min(width/bw,height/bh);
    }
  }
  const metres = 2**Math.round(Math.log2(64/ppm)), step = metres*ppm;
  $('scale').style.width = step+'px';
  say('scale',metres < 1 ? (metres*100)+' cm' : metres+' m');
  const matrix = mapTransform();
  c.transform(matrix.a,matrix.b,matrix.c,matrix.d,matrix.e,matrix.f);
  const radius = Math.hypot(width,height)/(2*ppm);
  c.strokeStyle = '#1d2c3c';
  c.lineWidth = 1/ppm;
  c.beginPath();
  for(let i=-Math.ceil(radius/metres);i<=Math.ceil(radius/metres);i++){
    const x = cx-cx%metres+i*metres, y = cy-cy%metres+i*metres;
    c.moveTo(x,cy-radius); c.lineTo(x,cy+radius);
    c.moveTo(cx-radius,y); c.lineTo(cx+radius,y);
  }
  c.stroke();
  // Do not present the last session's grid as the newly selected map.
  const selecting = navTab && !state.nav?.map;
  $('empty').hidden = !!raster && !selecting;
  $('viewRotation').hidden = !$('empty').hidden;
  if (selecting) return;
  if (raster) {
    const {g,img} = raster;
    c.save();
    c.translate(g.x,g.y);
    c.rotate(g.yaw);
    c.scale(g.res,-g.res);
    c.imageSmoothingEnabled = false;
    c.drawImage(img,0,-g.height);
    c.restore();
  }
  c.beginPath();
  for (const [x,y] of trail) c.lineTo(x,y);
  c.strokeStyle = '#0caf95';
  c.lineWidth = 2.5/ppm;
  c.stroke();
  if (state.nav?.map) drawNavigation();
  if (!connected || !state.pose) return;
  c.fillStyle = '#ff8336';
  const pts = state.points;
  for (let i=0;i<pts.length;i+=2) c.fillRect(pts[i]-1.5/ppm,pts[i+1]-1.5/ppm,3/ppm,3/ppm);
  const [x,y,angle] = state.pose;
  c.translate(x,y);
  c.rotate(angle);
  c.scale(1/ppm,1/ppm);
  c.fillStyle = '#147fe5';
  c.strokeStyle = '#fff';
  c.lineWidth = 2;
  c.beginPath();
  c.moveTo(14,0);c.lineTo(-10,10);c.lineTo(-6,0);c.lineTo(-10,-10);c.closePath();
  c.fill(); c.stroke();
}

function mapUpdate() {
  const g = state.grid;
  const tracking = connected && (state.mapping || state.nav?.busy);
  const p = tracking ? state.pose : null;
  const prev = trail.at(-1);
  if (!g) {
    raster = null;
    trail = [];
    autoFit = true;
  } else if (!loading && raster?.g.rev !== g.rev) {
    const img = new Image();
    loading = true;
    img.onload = () => {
      loading = false;
      if (state.grid && img.width === g.width && img.height === g.height) raster = {g,img};
      draw();
    };
    img.onerror = () => { loading = false; };
    img.src = '/map.png';
  }
  if (p && (!prev || Math.hypot(p[0]-prev[0],p[1]-prev[1])>.035)) {
    trail.push(p);
    if (trail.length>5000) trail.shift();
  }
  draw();
}
// 拖动或缩放时，让手指或鼠标下方的地图坐标保持不变。
function anchorView(point,x,y) {
  autoFit = false;
  const current = mapPoint(x,y);
  cx += point.x-current.x;
  cy += point.y-current.y;
  draw();
}
const clampScale = scale => Math.max(2,Math.min(1024,scale));
function zoom(factor,x=width/2,y=height/2) {
  const anchor = mapPoint(x,y);
  ppm = clampScale(ppm*factor);
  anchorView(anchor,x,y);
}
$('plus').onclick = () => zoom(1.4);
$('minus').onclick = () => zoom(1/1.4);
$('fit').onclick = () => { autoFit=true; draw(); };
canvas.onwheel = e => {
  e.preventDefault();
  if (drag) return;
  if (e.shiftKey && raster) view.rotate(Math.sign(e.deltaY || e.deltaX));
  else zoom(e.deltaY>0 ? .85 : 1/.85,e.offsetX,e.offsetY);
};
canvas.oncontextmenu = e => e.preventDefault();
function gesture(a,b) {
  const dx = b.x-a.x, dy = b.y-a.y;
  return {x:(a.x+b.x)/2, y:(a.y+b.y)/2, span:Math.max(1,Math.hypot(dx,dy)),
          degrees:Math.atan2(dy,dx)*180/Math.PI};
}
canvas.onpointerdown = e => {
  // 仅在浏览时启用双指手势，选点和设置朝向始终由同一根手指完成。
  if (drag?.touch && !drag.second && e.pointerType === 'touch' && raster) {
    canvas.setPointerCapture(e.pointerId);
    drag.second = {id:e.pointerId,x:e.offsetX,y:e.offsetY};
    const start = gesture(drag,drag.second);
    drag.anchor = mapPoint(start.x,start.y);
    drag.scale = ppm/start.span;
    drag.rotation = view.degrees-start.degrees;
    return;
  }
  if (drag || (e.button !== 0 && e.button !== 2)) return;
  canvas.setPointerCapture(e.pointerId);
  drag = {id:e.pointerId, x:e.offsetX, y:e.offsetY};
  if (e.button === 2) {
    drag.rotation = view.degrees;
  } else if (picking && state.grid) {
    const {x,y} = mapPoint(e.offsetX,e.offsetY);
    marker = {x,y,yaw:0,rev:state.grid.rev};
    drag.pick = {x:e.clientX,y:e.clientY};
    update();
    draw();
  } else {
    drag.anchor = mapPoint(e.offsetX,e.offsetY);
    drag.touch = e.pointerType === 'touch';
  }
};
canvas.onpointermove = e => {
  if (drag?.id !== e.pointerId && drag?.second?.id !== e.pointerId) return;
  if (drag.second) {
    const finger = e.pointerId === drag.id ? drag : drag.second;
    finger.x = e.offsetX;
    finger.y = e.offsetY;
    const now = gesture(drag,drag.second);
    view.set(drag.rotation+now.degrees);
    ppm = clampScale(drag.scale*now.span);
    anchorView(drag.anchor,now.x,now.y);
    return;
  }
  if (drag.rotation !== undefined) {
    if (raster) {
      view.set(drag.rotation+(e.offsetX-drag.x)/2);
      draw();
    }
    return;
  }
  if (drag.pick) {
    const dx = e.clientX-drag.pick.x, dy = e.clientY-drag.pick.y;
    if (marker && Math.hypot(dx,dy)>4) {
      // 选点后确认按钮可能改变画布尺寸。方向只取拖动向量，不叠加平移量。
      const v = mapTransform().inverse().transformPoint({x:dx,y:dy,w:0});
      marker.yaw = Math.atan2(v.y,v.x);
    }
    draw();
    update();
    return;
  }
  drag.x = e.offsetX;
  drag.y = e.offsetY;
  anchorView(drag.anchor,drag.x,drag.y);
};
canvas.onlostpointercapture = e => {
  if (drag?.id === e.pointerId || drag?.second?.id === e.pointerId) drag=null;
};
new ResizeObserver(draw).observe(canvas);

let navTab = false, picking = '', marker = null, loadingMaps = false;
// 每个目标单独生成标识，刷新原标签页可恢复心跳。旁观页不能从 /state 获取标识。
const goalKey = 'jdbot.activeGoal';
let goalId = '', submitted = 0;
try {
  const saved = JSON.parse(sessionStorage.getItem(goalKey));
  if (saved) ({goalId, submitted} = saved);
} catch {}
function rememberGoal(value) {
  goalId = value;
  submitted = state.stamp;
  try {
    if (value) sessionStorage.setItem(goalKey, JSON.stringify({goalId, submitted}));
    else sessionStorage.removeItem(goalKey);
  } catch {} // 浏览器禁用存储时仍支持当前页面断线重连。
}
function clearPick() {
  picking = '';
  marker = null;
  drag = null;
}
async function refreshMaps(preferred) {
  if (loadingMaps) return;
  loadingMaps = true;
  const select = $('maps');
  $('navToggle').disabled = true;
  try {
    const response = await fetch('/maps',{signal:AbortSignal.timeout(3000)});
    if (!response.ok) throw new Error();
    const maps = await response.json();
    const wanted = state.nav?.map || preferred || select.value;
    select.replaceChildren(...maps.map(m => new Option(
      m.name+(m.key.startsWith('package/') ? ' · 导航包' : ''),m.key)));
    if (maps.some(m => m.key === wanted)) select.value = wanted;
    if (!maps.length) select.add(new Option('暂无地图，请先建图并保存',''));
    return true;
  } catch { warn('无法获取地图列表'); }
  finally { loadingMaps = false; update(); }
}
$('refresh').onclick = () => refreshMaps();
$('mappingTab').onclick = () => { navTab = false; update(); };
$('navTab').onclick = () => { navTab = true; update(); refreshMaps(); };
for (const select of [$('maps'), $('navParams'), $('navLocalization'), $('navOdom')]) {
  select.onfocus = () => halt();
  select.onchange = () => { select.blur(); update(); };
}
$('navComposition').onfocus = () => halt();
$('navToggle').onclick = () => {
  clearPick();
  if (state.nav.map) {
    rememberGoal('');
    action('/nav/stop');
  } else action('/nav/start',{map:$('maps').value, params:$('navParams').value,
                           localization:$('navLocalization').value, use_composition:$('navComposition').checked,
                           odom_mode:$('navOdom').value});
};
$('relocalize').onclick = () => {
  if (!state.grid || busy || $('relocalize').disabled) return;
  clearPick();
  trail = [];
  action('/nav/relocalize',{rev:state.grid.rev,stamp:state.stamp});
};
for (const type of ['initial','goal']) {
  $(type).onclick = () => {
    halt();
    const next = type === picking ? '' : type;
    clearPick();
    picking = next;
    update();
    draw();
  };
}
$('confirm').onclick = async () => {
  if (busy || !marker || !picking || document.hidden) return;
  const isGoal = picking === 'goal';
  busy = true;
  errorUntil = 0;
  update();
  try {
    if (isGoal) rememberGoal(randomId());
    await post('/nav/'+picking, {...marker,id:isGoal ? goalId : id,stamp:state.stamp});
    trail = [];
    clearPick();
  } catch(e) {
    // 请求可能已到达车端。响应丢失时等待 /state，不能盲目停车或重发目标。
    if (isGoal && e.name === 'Error') rememberGoal('');
    if (isGoal && e.name !== 'Error') clearPick();
    warn(isGoal && e.name !== 'Error' ? '目标未确认，请核对车端状态' : e.message);
  } finally {busy=false;update();draw();}
};
$('cancelGoal').onclick = () => halt(true);
function renewGoal() {
  if (goalId && connected && state.nav?.busy && !document.hidden)
    post('/nav/pulse',{id:goalId,stamp:state.stamp}).catch(()=>{});
}
setInterval(renewGoal, 500);
document.addEventListener('visibilitychange', renewGoal);

function updateNavigation(n,online) {
  const active = !!n.map, pending = busy || state.stopping || !connected;
  if (active && !navTab) {navTab = true; refreshMaps();}
  if (state.mapping) navTab = false;
  if (n.busy) clearPick();
  $('navTab').disabled = !!state.mapping || !!pending;
  $('mappingTab').disabled = active || !!pending;
  $('navTab').setAttribute('aria-pressed',navTab);
  $('mappingTab').setAttribute('aria-pressed',!navTab);
  $('mappingPanel').hidden = navTab;
  $('navPanel').hidden = !navTab;
  $('maps').disabled = active || loadingMaps || !!pending;
  $('refresh').disabled = $('maps').disabled;
  $('navParams').disabled = active || !!pending;
  $('navLocalization').disabled = active || !!pending;
  $('navOdom').disabled = active || !!pending;
  if (active) $('navOdom').value = n.odom_mode;
  $('navComposition').disabled = active || !!pending;
  if (active) $('navComposition').checked = !!n.use_composition;
  if (active && n.method) $('navLocalization').value = n.method;
  if (active && n.params && $('navParams').value !== n.params) $('navParams').value = n.params;
  say('navAlgorithms', $('navParams').selectedOptions[0]?.title || '');
  if (active && $('maps').value !== n.map) $('maps').value = n.map;
  $('navToggle').disabled = state.switching || !!pending || (!active && (!online || !$('maps').value || loadingMaps));
  $('navToggle').classList.toggle('stop',active);
  say('navToggle',active ? '停止导航服务' : '启动导航');
  const loc = n.localization || {};
  const locating = loc.active || loc.waiting;
  if (picking === 'goal' && (locating || !n.localized)) clearPick();
  $('autoPose').hidden = !active;
  $('autoPose').dataset.phase = loc.phase || 'idle';
  const ofl = n.method === 'ofl';
  const hybrid = n.method === 'ofl_prism';
  const predicting = ofl && loc.phase === 'predicting';
  say('poseLabel',hybrid ? (n.localized ? 'PRISM-Loc 跟踪中' : loc.phase === 'lost' ? 'PRISM-Loc 跟踪中断' :
      loc.phase === 'failed' ? '定位未通过' : loc.phase === 'searching' ? 'OFL 全图定位中' :
      'PRISM-Loc 确认中') :
      ofl ? (predicting ? '里程计推算中' : loc.phase === 'recovering' ? 'OFL 局部恢复中' : n.localized ? 'OFL 跟踪中' : loc.phase === 'lost' ? 'OFL 跟踪中断' :
      loc.phase === 'failed' ? 'OFL 匹配未通过' : loc.waiting ? 'OFL 验证中' : 'OFL 定位中') :
      loc.phase === 'failed' ? '定位未通过' : loc.waiting ? '等待确认' :
      loc.active ? '自动定位中' : n.localized ? (loc.phase === 'manual' ? '手动定位成功' : '自动定位成功') : '等待定位');
  const hint = picking === 'initial' ? '在地图上按住小车位置，向车头方向拖动。' :
    (ofl || hybrid) && (!n.localized || predicting) ? loc.message :
    n.busy ? '导航中，如需调整定位，请先取消目标。' :
    loc.active || loc.phase === 'failed' ? loc.message :
    n.localized ? '橙色激光点与墙线错位时，请重新定位。' : n.status || '可重新定位，或手动设置位置和朝向。';
  say('poseMessage',hint || '');
  $('navTools').hidden = !active;
  const canPick = online && (n.canLocate ?? n.ready) && !n.busy && !pending && state.grid && raster?.g.rev === state.grid.rev;
  $('relocalize').disabled = !canPick || !!locating || !!held.size || !!picking;
  $('initial').disabled = !canPick || !!loc.waiting || picking === 'goal';
  $('goal').disabled = !canPick || !n.ready || locating || !n.localized || !state.pose || picking === 'initial';
  for (const type of ['initial','goal']) {
    $(type).classList.toggle('chosen',type===picking);
    say(type,type===picking ? '取消选点' : type==='initial' ? '手动定位' : '目标点');
  }
  // Keep the coordinates and confirmation with the action that owns the pick.
  const details = picking === 'initial' ? $('autoPose') : $('goalDetails');
  if ($('pickDetails').parentElement !== details) details.append($('pickDetails'));
  const kind = picking==='initial' ? '初始位姿' : '目标点';
  $('pickGuide').hidden = !picking;
  say('pickGuide',kind+' · 按住地图拖动设置朝向');
  canvas.classList.toggle('picking',!!picking);
  $('confirm').hidden = !marker;
  $('confirm').disabled = !picking || $(picking).disabled;
  say('confirm',picking==='initial' ? '确认初始位姿' : '发送导航目标');
  $('cancelGoal').hidden = !n.busy;
  const stage = !active ? '等待选图' : !state.scan ? '等待雷达' : !n.odom ? '等待里程计' :
    !state.grid ? '加载地图' : predicting ? '里程计推算中' : ofl && loc.phase === 'recovering' ? '局部恢复中' :
    hybrid && !n.localized ? $('poseLabel').textContent : ofl && !n.localized ? (loc.phase === 'failed' ? '定位未通过' : 'OFL 定位中') : !n.ready ? '等待 Nav2' : n.busy ? n.status :
    locating ? '定位中' : loc.phase === 'failed' ? '定位未通过' : !n.localized ? '设置初始位姿' : !state.pose ? '等待定位' : '导航就绪';
  const position = marker ? [marker.x,marker.y,marker.yaw] : n.busy ? n.target : null;
  say('guide',position ? 'X '+position[0].toFixed(2)+' m　Y '+position[1].toFixed(2)+' m　'+
    Math.round(position[2]*180/Math.PI)+'°' : picking ? '点击选择位置，拖动指定朝向，确认后生效。' :
    !n.ready ? stage : !n.localized ? '请标出小车在地图上的实际位置和朝向。' :
    '核对激光点与地图是否对齐，再选取目标点。');
  $('guide').hidden = (!picking && !n.busy) || (picking === 'initial' && !marker);
  const showStatus = n.ready && !locating && loc.phase !== 'failed' && n.localized && n.status &&
    !n.status.startsWith('自动定位成功') && !n.status.startsWith('已收到定位更新');
  const sending = picking === 'goal';
  $('navInfo').hidden = !active || (!sending && (picking || !(n.busy || n.stop_reason || showStatus)));
  let info = n.status || stage;
  if (sending) {
    info = '断线后小车可能继续行驶最多 ' + n.heartbeat_timeout_s + ' 秒。需要停车请主动取消。';
  } else if (n.stop_reason) {
    info = (n.busy ? '正在停止' : '上次任务结束') + ' · ' + n.stop_reason;
  } else if (n.busy && !connected) {
    info = '正在重连，小车可能仍在行驶';
  } else if (n.busy && n.heartbeat_age_ms > 2000) {
    const left = Math.max(0, Math.ceil(n.heartbeat_timeout_s - n.heartbeat_age_ms / 1000));
    info += ' · 等待发起页面恢复，约 ' + left + ' 秒后停车';
  } else if (n.distance != null) {
    info += ' · 剩余 ' + n.distance.toFixed(2)+' m';
  }
  say('navInfo', info);
  return navTab ? stage : '';
}
function drawNavigation() {
  const n = state.nav;
  c.save();
  if (connected && n.busy && n.plan.length) {
    c.beginPath();
    for (const [x,y] of n.plan) c.lineTo(x,y);
    c.strokeStyle='#9853ee';
    c.lineWidth=3/ppm;
    c.stroke();
  }
  const point = marker ? [marker.x,marker.y,marker.yaw] : (connected && n.busy ? n.target : null);
  if (point) {
    c.translate(point[0],point[1]);
    c.rotate(point[2]);
    c.scale(1/ppm,1/ppm);
    c.fillStyle = picking==='initial' ? '#009781' : '#8e3deb';
    c.strokeStyle = '#fff';
    c.lineWidth = 2;
    c.beginPath(); c.arc(0,0,7,0,2*Math.PI); c.fill(); c.stroke();
    c.beginPath();
    c.moveTo(6,-3); c.lineTo(24,-3); c.lineTo(24,-9); c.lineTo(39,0);
    c.lineTo(24,9); c.lineTo(24,3); c.lineTo(6,3); c.closePath();
    c.fill(); c.stroke();
  }
  c.restore();
}

async function poll() {
  try {
    const timeout = (state.nav?.busy || goalId) && !held.size ? 4000 : 750;
    const response = await fetch('/state',{signal:AbortSignal.timeout(timeout)});
    if (!response.ok) throw new Error();
    const next = await response.json();
    // Navigation history belongs to a single goal, even when another tab sends it.
    if (next.nav.map && (!next.nav.busy || !state.nav?.busy ||
        next.nav.target?.some((value,i) => value !== state.nav.target?.[i]))) {
      trail = [];
    }
    if (state.saving && next.saved !== state.saved) $('name').value = mapName();
    if (next.stamp < state.stamp) { ignoreThrough = 0; halt(); raster = null; trail = []; }
    if (!state.limits) setupSpeeds(next.limits);
    if (next.nav.map !== state.nav?.map || (next.mapping && !state.mapping)) {
      clearPick();
      view.set(0);
      raster = null;
      trail = [];
      autoFit = true;
    }
    const resume = !connected || !state.nav?.busy;
    // 发送目标前的轮询响应可能晚到，等目标请求的 1 秒有效期过去再清理标识。
    if (goalId && !next.nav.busy && !busy && (!next.nav.map || next.stamp > submitted + 1000))
      rememberGoal('');
    if (next.nav.map && (!next.nav.localized || next.nav.localization?.active)) { next.pose = null; next.points = []; }
    if (next.nav.busy && held.size) halt();
    if (next.nav.busy || (next.grid?.rev !== state.grid?.rev && picking)) clearPick();
    state = next;
    received = performance.now();
    connected = true;
    if (resume) renewGoal();
    if (!state.online || state.switching || state.nav?.localization?.active || state.nav?.localization?.waiting) halt();
  } catch {
    connected = false;
    if (state.nav?.map) trail = [];
    halt();
  }
  update();
  mapUpdate();
  setTimeout(poll,connected ? 140 : 900);
}
poll();
