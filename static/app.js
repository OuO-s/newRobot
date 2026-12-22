// 天链机器人远程控制 - 前端逻辑(原生 JS,8 Tab)
'use strict';

const API = {
  health:        () => fetch('/api/health').then(r => r.json()),
  connect:       (host, wp, ap) => post('/api/connect', { host, web_port: wp, arm_port: ap }),
  disconnect:    () => post('/api/disconnect', {}),
  estop:         () => post('/api/arm/emergency_stop', {}),
  speedGet:      () => fetch('/api/speed').then(r => r.json()),
  speedSet:      (b) => post('/api/speed', b),
  armPowerOn:    (name, sp) => post('/api/arm/power_on', { robot_name: name, speed: sp }),
  armPowerOff:   (name) => post('/api/arm/power_off', { robot_name: name }),
  jointJog:      (b) => post('/api/arm/joint_jog', b),
  jogReset:      (arm) => post(`/api/arm/jog_reset?arm=${encodeURIComponent(arm)}`, {}),
  status:        () => fetch('/api/status').then(r => r.json()),
  statusStream:  () => new EventSource('/api/status/stream'),
  liftInfo:      () => fetch('/api/lift/info').then(r => r.json()),
  liftMove:      (d, sp, dir) => post('/api/lift/move', { distance: d, speed: sp, direction: dir }),
  liftStop:      () => post('/api/lift/stop', {}),
  liftHoming:    () => post('/api/lift/homing', {}),
  liftClearErr:  () => post('/api/lift/clear_error', {}),
  waistMove:     (a) => post('/api/waist/move', { angle: a }),
  headMove:      (a) => post('/api/head/move', { angle: a }),
  cartCurrent:   (arm) => fetch(`/api/cartesian/current?arm=${arm}`).then(r => r.json()),
  cartJog:       (b) => post('/api/cartesian/jog', b),
  cartRotate:    (b) => post('/api/cartesian/rotate', b),
  cartMoveTo:    (b) => post('/api/cartesian/move_to', b),
  gripper:       (side, pos, sp) => post('/api/gripper', { side, position: pos, speed: sp }),
  teachList:     (kind) => fetch(`/api/teach/${kind}/list`).then(r => r.json()),
  teachLoad:     (kind, name) => fetch(`/api/teach/${kind}/load?name=${encodeURIComponent(name)}`).then(r => r.json()),
  teachDelete:   (kind, name) => fetch(`/api/teach/${kind}/delete?name=${encodeURIComponent(name)}`, { method: 'DELETE' }).then(r => r.json()),
  teachSave:     (b) => post('/api/teach/save', b),
  teachPlayJ:    (b) => post('/api/teach/joint/play', b),
  teachPlayC:    (b) => post('/api/teach/cart/play', b),
  poseList:      (arm) => fetch(`/api/pose/list?arm=${arm}`).then(r => r.json()),
  poseSave:      (b) => post('/api/pose/save', b),
  poseGoto:      (b) => post('/api/pose/goto', b),
  poseDelete:    (b) => post('/api/pose/delete', b),
  poseSvcHealth: () => fetch('/api/pose_service/health').then(r => r.json()),
  cameraMeta:    () => fetch('/api/camera/meta').then(r => r.json()),
  poseSvcStart:  () => post('/api/pose_service/start', {}),
  poseSvcStop:   () => post('/api/pose_service/stop', {}),
  poseDetect:    (b) => post('/api/pose_service/detect', b),
  poseModels:    () => fetch('/api/pose_service/models').then(r => r.json()),
  poseModelSet:  (b) => post('/api/pose_service/model', b),
  pkConfigGet:   () => fetch('/api/pick/config').then(r => r.json()),
  pkConfigSet:   (b) => post('/api/pick/config', b),
  pkDepthHealth: () => fetch('/api/pick/depth/health').then(r => r.json()),
  pkTeachScan:   () => post('/api/pick/teach/scan_pose', {}),
  pkTeachHover:  () => post('/api/pick/teach/hover_pose', {}),
  pkHoverClear:  () => post('/api/pick/teach/hover_pose?clear=1', {}),
  pkTeachAvoid:  () => post('/api/pick/teach/avoid_pose', {}),
  pkAvoidClear:  () => post('/api/pick/teach/avoid_pose?clear=1', {}),
  pkTeachAlign:  (b) => post('/api/pick/teach/align', b),
  pkScan:        (b) => post('/api/pick/scan', b),
  pkStart:       (b) => post('/api/pick/start', b),
  pkStatus:      () => fetch('/api/pick/status').then(r => r.json()),
  pkStop:        () => post('/api/pick/stop', {}),
  pkReturn:      () => post('/api/pick/return', {}),
  ivGet:         () => fetch('/api/intervention').then(r => r.json()),
  ivAck:         (b) => post('/api/intervention/ack', b || {}),
  ivTest:        () => post('/api/intervention/test', {}),
  ivHookSet:     (url) => post('/api/intervention/webhook', { webhook_url: url }),
  // 流水线因某袋不可达挂起时,人工确认继续(跳过这袋吸下一袋)
  flManualResume: (b) => post('/api/flow/manual_check/resume', b || {}),
  // 告警中心(2026-12-09): 上面 iv*/flManualResume 的正式接口。服务还没重启到新版时
  // 这几个是 404 —— 调用处(alFetch / alPost)据状态码自动回退到上面那几个旧接口
  alGet:     () => fetch('/api/alerts').then(r => r.ok ? r.json()
    : Promise.reject(Object.assign(new Error('HTTP ' + r.status), { status: r.status }))),
  alAck:     (b) => post('/api/alerts/ack', b || {}),
  alResume:  (b) => post('/api/alerts/resume', b || {}),
  flConfigGet:   () => fetch('/api/flow/config').then(r => r.json()),
  flConfigSet:   (b) => post('/api/flow/config', b),
  flCutterStatus: () => fetch('/api/flow/cutter/status').then(r => {
    if (!r.ok) return r.json().then(d => { throw new Error(d.detail || r.statusText); });
    return r.json();
  }),
  flCutterCmd:   (b) => post('/api/flow/cutter/cmd', b),
  flFlowSwitch:  (name) => post('/api/flow/flows/active', { name }),
  flFlowCreate:  (name, copyFrom) => post('/api/flow/flows/create', { name, copy_from: copyFrom }),
  flFlowDel:     (name) => post('/api/flow/flows/delete', { name }),
  // 示教/试跑的 low(2026-12-10 B4 分层放料): false=原点位(高位,缺省)/
  //   true=该仓『第 1 次(低位)』(仅右臂 B4_place;旧后端会忽略此字段)
  flWpAdd:       (arm, action, bin, low) => post('/api/flow/teach/waypoint', { arm, action, bin: bin || 'L', low: !!low }),
  flWpDelLast:   (arm, action, n, bin, low) => post('/api/flow/teach/waypoint/delete', { arm, action, index: n, bin: bin || 'L', low: !!low }),
  flWpOverwrite: (arm, action, index, bin, low) => post('/api/flow/teach/waypoint/overwrite', { arm, action, index, bin: bin || 'L', low: !!low }),
  flTitle:       (arm, action, title) => post('/api/flow/action/title', { arm, action, title }),
  // 动作『直线到达』开关(2026-12-10): true=各路点按示教位姿走笛卡尔直线(与吸取下探同一种走法)
  flLinear:      (arm, action, linear) => post('/api/flow/action/linear', { arm, action, linear }),
  flWpMove:      (arm, action, index, offset, bin, low) => post('/api/flow/teach/waypoint/move', { arm, action, index, offset, bin: bin || 'L', low: !!low }),
  flCenterMark:  (arm, action, index, center, bin, low) => post('/api/flow/teach/center_mark', { arm, action, index, center, bin: bin || 'L', low: !!low }),
  flWpWait:      (arm, action, index, seconds, bin, low) => post('/api/flow/teach/waypoint/wait', { arm, action, index, seconds, bin: bin || 'L', low: !!low }),
  flWpClear:     (arm, action, bin, low) => post('/api/flow/teach/clear', { arm, action, bin: bin || 'L', low: !!low }),
  flBinSplit:    (arm, action, split) => post('/api/flow/teach/bin_split', { arm, action, split }),
  flVac:         (b) => post('/api/flow/action/vacuum', b),
  flPlay:        (arm, action, bin, low) => post('/api/flow/action/play', { arm, action, bin: bin || 'L', low: !!low }),
  flPlayStop:    () => post('/api/flow/action/play/stop', {}),
  flPlayStatus:  () => fetch('/api/flow/action/play/status').then(r => r.json()),
  // 点位调试(2026-12-22, 后端 flow_debug.py)
  flDbgStart:    (arm, pbvs) => post('/api/flow/debug/start', pbvs == null ? { arm } : { arm, pbvs }),
  flDbgGoto:     (arm, action, index, bin, low) => post('/api/flow/debug/goto', { arm, action, index, bin: bin || 'L', low: !!low }),
  flDbgStop:     (arm) => post('/api/flow/debug/stop', { arm }),
  flDbgExit:     (arm) => post('/api/flow/debug/exit', { arm }),
  flDbgAdopt:    (arm) => post('/api/flow/debug/adopt', { arm }),
  flDbgStatus:   () => fetch('/api/flow/debug/status').then(r => r.json()),
  flRefRecord:   (arm, which) => post('/api/flow/teach/align_ref', { arm, which }),
  flAlignTest:   (arm, which) => post('/api/flow/align/test', { arm, which }),
  flAlignGoto:   (arm, which) => post('/api/flow/align/goto', { arm, which }),
  flAlignFix:    (arm, which) => post('/api/flow/align/fix', { arm, which }),
  flObsRecord:   (arm, which) => post('/api/flow/teach/obs_pose', { arm, which }),
  flStart:       (b) => post('/api/flow/start', b),
  flStop:        () => post('/api/flow/stop', {}),
  flStepOk:      () => post('/api/flow/step/confirm', {}),
  flStatus:      () => fetch('/api/flow/status').then(r => r.json()),
  ikAvail:       () => fetch('/api/ik/availability').then(r => r.json()),
  camStart:      (cam, ms) => post('/api/camera/start', { cam, interval_ms: ms }),
  camStop:       (cam) => post('/api/camera/stop?cam=' + encodeURIComponent(cam)),
  camStreamUrl:  (cam, fps) => `/api/camera/stream?cam=${cam}&fps=${fps}`,
  camSnapUrl:    (cam) => `/api/camera/snapshot?cam=${cam}`,
  chConn:        (host, port) => post('/api/chassis/connect', { host, port }),
  chDisc:        () => post('/api/chassis/disconnect', {}),
  chPose:        () => fetch('/api/chassis/pose').then(r => r.json()),
  chLaser:       () => fetch('/api/chassis/laser').then(r => r.json()),
  chMap:         (refresh) => fetch(`/api/chassis/map?refresh=${refresh?'true':'false'}`).then(r => r.blob()),
  chMoveTo:      (x, y, yaw, precise = true, mode = 0, speedRatio = null, slow = null) =>
    post('/api/chassis/move_to', { x, y, yaw, precise, mode, speed_ratio: speedRatio,
                                   slowdown: !!slow, slow_dist: slow ? slow.dist : 0.5,
                                   slow_speed: slow ? slow.speed : 0.2 }),
  chRotate:      (a) => post('/api/chassis/rotate_to', { angle_rad: a }),
  chHome:        (dock) => post('/api/chassis/go_home', { dock }),
  chCancel:      () => post('/api/chassis/cancel', {}),
  chJoystick:    (dir, dur) => post('/api/chassis/joystick', { direction: dir, duration_ms: dur }),
  chSetPose:     (x, y, yaw) => post('/api/chassis/set_pose', { x, y, yaw }),
  chRelocalize:  (rotate, timeout_s, area_half_m) => post('/api/chassis/relocalize', { rotate, timeout_s, area_half_m }),
  chRelocStatus: () => fetch('/api/chassis/relocalize/status').then(r => {
    if (!r.ok) return r.json().then(d => { throw new Error(d.detail || r.statusText); });
    return r.json();
  }),
  chMapSave:     () => post('/api/chassis/map_save', {}),
  chMapReload:   () => post('/api/chassis/map_reload', {}),
  chPois:        () => fetch('/api/chassis/pois').then(r => r.json()),
  chArtifacts:   () => fetch('/api/chassis/artifacts').then(r => r.json()),
  chMaxSpeedGet: () => fetch('/api/chassis/max_speed').then(r => r.json()),
  chMaxSpeedSet: (max_moving_speed) => post('/api/chassis/max_speed', { max_moving_speed }),
  chPoisAdd:     (name, x, y, yaw) => post('/api/chassis/pois/add', { name, x, y, yaw }),
  chPoisEdit:    (id, name, x, y, yaw) => post('/api/chassis/pois/edit', { id, name, x, y, yaw }),
  chPoisDelete:  (id) => post('/api/chassis/pois/delete', { id }),
  chPoisImport:  (pois) => post('/api/chassis/pois/import', { pois }),
  chDocks:       () => fetch('/api/chassis/homedocks').then(r => r.json()),
  chPower:       () => fetch('/api/chassis/power').then(r => r.json()),
  chHealth:      () => fetch('/api/chassis/health').then(r => r.json()),
  chActionCur:   () => fetch('/api/chassis/action_current').then(r => r.json()),
  chActionGet:   (id) => fetch('/api/chassis/action/' + id).then(r => r.json()),
  chMapping:     (enable) => post('/api/chassis/mapping', { enable }),
  chPatrolStart:  (body) => post('/api/chassis/patrol/start', body),
  chPatrolStop:   () => post('/api/chassis/patrol/stop', {}),
  chPatrolStatus: () => fetch('/api/chassis/patrol/status').then(r => r.json()),
  chPatrolLogs:   () => fetch('/api/chassis/patrol/logs').then(r => r.json()),
  // 底盘流水线协作
  tuStatus:       () => fetch('/api/tour/status').then(r => r.json()),
  tuConfigGet:    () => fetch('/api/tour/config').then(r => r.json()),
  tuConfigSet:    (b) => post('/api/tour/config', b),
  tuReadiness:    () => fetch('/api/tour/readiness').then(r => r.json()),
  tuPoseRecord:   (which, arm) => post('/api/tour/pose/record', { which, arm }),
  tuPosePlay:     (which, arm) => post('/api/tour/pose/play', { which, arm }),
  tuPoseClear:    (which, arm) => post('/api/tour/pose/clear', { which, arm }),
  tuStart:        (b) => post('/api/tour/start', b),
  tuPause:        () => post('/api/tour/pause', {}),
  tuTerminate:    () => post('/api/tour/terminate', {}),
  tuResume:       (action) => post('/api/tour/resume', { action }),
  tuLogs:         () => fetch('/api/tour/logs').then(r => r.json()),
};

async function post(url, body) {
  const r = await fetch(url, { method: 'POST',
                                headers: { 'Content-Type': 'application/json' },
                                body: JSON.stringify(body) });
  let data = {};
  try { data = await r.json(); } catch {}
  if (!r.ok) {
    const e = new Error(data.detail || r.statusText);
    e.status = r.status;          // 调用方据 HTTP 状态码兜底(如新接口 404 → 回退旧接口)
    throw e;
  }
  return data;
}

// ===== Toast =====
const $toast = document.getElementById('toast');
let _toastTimer = null;
function toast(msg, type = '') {
  $toast.textContent = msg;
  $toast.className = 'toast show ' + type;
  clearTimeout(_toastTimer);
  _toastTimer = setTimeout(() => $toast.className = 'toast', 2400);
}

function fmt(v, n = 3) {
  if (v === null || v === undefined) return '-';
  if (typeof v !== 'number') return String(v);
  return v.toFixed(n);
}
function fmtArr(a, n = 3) {
  if (!Array.isArray(a)) return '-';
  return '[' + a.map(v => fmt(v, n)).join(', ') + ']';
}
function fmtPose(p) {
  if (!p || typeof p !== 'object') return '-';
  const pos = p.position || p.pos;
  const quat = p.orientation || p.quat;
  const rpy = p.rpy;
  let s = '';
  if (Array.isArray(pos))  s += `pos   : ${fmtArr(pos, 4)}\n`;
  if (Array.isArray(quat)) s += `quat  : ${fmtArr(quat, 4)}\n`;
  if (Array.isArray(rpy))  s += `rpy°  : ${fmtArr(rpy, 2)}`;
  return s || '-';
}
// 笛卡尔 Tab 专用:平移显示成 mm(0.1mm 分辨率),便于微调对准
function fmtPoseMm(p) {
  if (!p || typeof p !== 'object') return '-';
  const pos = p.position || p.pos;
  const quat = p.orientation || p.quat;
  const rpy = p.rpy;
  let s = '';
  if (Array.isArray(pos))  s += `pos mm: ${fmtArr(pos.map(v => v * 1000), 1)}\n`;
  if (Array.isArray(quat)) s += `quat  : ${fmtArr(quat, 4)}\n`;
  if (Array.isArray(rpy))  s += `rpy°  : ${fmtArr(rpy, 2)}`;
  return s || '-';
}

// ===== Tabs =====
document.querySelectorAll('.tab').forEach(t => {
  t.addEventListener('click', () => {
    document.querySelectorAll('.tab').forEach(x => x.classList.remove('active'));
    document.querySelectorAll('.panel').forEach(x => x.classList.remove('active'));
    t.classList.add('active');
    document.getElementById('tab-' + t.dataset.tab).classList.add('active');
    if (t.dataset.tab === 'chassis') refreshMap();
    if (t.dataset.tab === 'cart') { cartRefreshPose(true); refreshEffector(); }
    if (t.dataset.tab === 'cart-teach') ctRefreshCurrent();
    if (t.dataset.tab === 'tour') tuRefresh();
  });
});

// ===== Topbar (connect + estop) =====
const $connStatus = document.getElementById('connStatus');
const $btnConnect = document.getElementById('btnConnect');
const $btnEstop = document.getElementById('btnEstop');

$btnConnect.addEventListener('click', async () => {
  const host = document.getElementById('robotHost').value.trim();
  if (!host) { toast('请输入 IP', 'error'); return; }
  $btnConnect.disabled = true;
  try {
    const r = await API.connect(host, 5000, 8000);
    toast('连接成功: arm=' + (r.arm_ok ? 'ok' : '不可达'), 'success');
    $connStatus.textContent = '已连接';
    $connStatus.className = 'badge on';
    localStorage.setItem('robotHost', host);
    startStatusStream();
    refreshIkBadge();
  } catch (e) {
    toast('连接失败: ' + e.message, 'error');
  } finally {
    $btnConnect.disabled = false;
  }
});

document.getElementById('btnDisconnect').addEventListener('click', async () => {
  try { await API.disconnect(); } catch {}
  $connStatus.textContent = '未连接';
  $connStatus.className = 'badge off';
  stopStatusStream();
  stopAllCameras();
});

$btnEstop.addEventListener('click', async () => {
  if (!confirm('确认全局急停?')) return;
  try { await API.estop(); toast('已发送急停', 'success'); }
  catch (e) { toast('急停失败: ' + e.message, 'error'); }
});

const savedHost = localStorage.getItem('robotHost');
if (savedHost) document.getElementById('robotHost').value = savedHost;

// ===== 全局速度(双臂分别) =====
// 顶栏唯一入口;点动/笛卡尔/示教回放/点位直达/吸取/流水线的臂运动速度
// 全部由后端按下发时的全局速度解析(请求不显式带 speed 即可)。
// 后端持久化 → 多浏览器标签共享;改动即时生效(下一拍/下一段即用新值)。
const GSPD = { armleft: 15, armright: 15 };
let _gspdTimer = null;

function gspd(arm) { return GSPD[arm] || 15; }

function gspdSync(range, num, arm, v) {
  v = Math.max(1, Math.min(100, Math.round(+v) || 15));
  range.value = v;
  num.value = v;
  GSPD[arm] = v;
  clearTimeout(_gspdTimer);                    // 拖动过程合并成一次保存
  _gspdTimer = setTimeout(() => {
    API.speedSet({ [arm]: v })
      .catch(e => toast('全局速度保存失败: ' + e.message, 'error'));
  }, 250);
}

function gspdBind(rangeId, numId, arm) {
  const range = document.getElementById(rangeId);
  const num = document.getElementById(numId);
  range.addEventListener('input', () => gspdSync(range, num, arm, range.value));
  num.addEventListener('change', () => gspdSync(range, num, arm, num.value));
}

async function gspdInit() {
  try { Object.assign(GSPD, await API.speedGet()); } catch {}
  for (const [r, n, arm] of [['gspdL', 'gspdLn', 'armleft'],
                             ['gspdR', 'gspdRn', 'armright']]) {
    document.getElementById(r).value = gspd(arm);
    document.getElementById(n).value = gspd(arm);
  }
}
gspdBind('gspdL', 'gspdLn', 'armleft');
gspdBind('gspdR', 'gspdRn', 'armright');
gspdInit();

// ===== Status SSE =====
let sse = null;
function startStatusStream() {
  stopStatusStream();
  sse = API.statusStream();
  sse.onmessage = (e) => { try { renderStatus(JSON.parse(e.data)); } catch {} };
  sse.onerror = () => {
    $connStatus.textContent = '连接丢失';
    $connStatus.className = 'badge warn';
  };
}
function stopStatusStream() { if (sse) { sse.close(); sse = null; } }

const $em = document.getElementById('em');
const $lift = document.getElementById('lift');
const $waist = document.getElementById('waist');
const $head = document.getElementById('head');
const $cx = document.getElementById('cx');
const $cy = document.getElementById('cy');
const $cyaw = document.getElementById('cyaw');
const $joints = document.getElementById('joints');
const $epLeft = document.getElementById('epLeft');
const $epRight = document.getElementById('epRight');

function renderStatus(d) {
  $em.textContent = d.emergency ?? '-';
  $lift.textContent = d.lift ?? '-';
  $waist.textContent = d.waist ?? '-';
  $head.textContent = d.head ?? '-';
  $cx.textContent = fmt(d.chassis_pose?.x);
  $cy.textContent = fmt(d.chassis_pose?.y);
  $cyaw.textContent = fmt(d.chassis_pose?.yaw, 3);
  const j = d.joints;
  if (j && typeof j === 'object') {
    lastJoints.armleft = j.armleft;
    lastJoints.armright = j.armright;
    const row = (arm) => {
      const arr = j[arm];
      if (!Array.isArray(arr)) return '<td colspan="7" class="muted">-</td>';
      return arr.slice(0, 7).map(v => `<td>${fmt(v, 2)}</td>`).join('');
    };
    $joints.innerHTML =
      `<tr><td>左臂</td>${row('armleft')}</tr>` +
      `<tr><td>右臂</td>${row('armright')}</tr>`;
    syncJogFromStatus();
  }
  const ep = d.end_poses;
  if (ep && typeof ep === 'object') {
    $epLeft.textContent  = fmtPose(ep.armleft);
    $epRight.textContent = fmtPose(ep.armright);
  }
}

// ===== Status tab actions =====
document.querySelectorAll('[data-action]').forEach(btn => {
  btn.addEventListener('click', async () => {
    const a = btn.dataset.action;
    try {
      switch (a) {
        case 'arm-power-on':  await API.armPowerOn('both', 15); toast('已上电', 'success'); break;
        case 'arm-power-off': await API.armPowerOff('both');     toast('已下电', 'success'); break;
        case 'lift-up': {
          const d = +document.getElementById('liftUpDist').value || 0.05;
          await API.liftMove(d, 0.02, 0);
          break;
        }
        case 'lift-down': {
          const d = +document.getElementById('liftDnDist').value || 0.05;
          await API.liftMove(d, 0.02, 1);
          break;
        }
        case 'lift-stop':   await API.liftStop();   toast('升降停', 'success'); break;
        case 'lift-homing': await API.liftHoming(); toast('回零中...', 'success'); break;
        case 'lift-clear':  await API.liftClearErr(); toast('已清错', 'success'); break;
        case 'waist-move':  await API.waistMove(+document.getElementById('waistAng').value); break;
        case 'head-move':   await API.headMove(+document.getElementById('headAng').value); break;
      }
    } catch (e) { toast('失败: ' + e.message, 'error'); }
  });
});

async function refreshIkBadge() {
  const el = document.getElementById('ikAvail');
  try {
    const r = await API.ikAvail();
    el.textContent = r.available ? '✅ IK 子进程可用' : `⚠️ IK 不可用: ${r.reason}`;
  } catch (e) {
    el.textContent = 'IK 状态获取失败';
  }
}

// ===== 关节点动(按住持续平滑移动) =====
// 每个关节一行,− / + 按钮按住时按固定周期连续下发单点轨迹。
// 状态:JOBS[joint] = {timer, dir, seq} —— dir=+1/-1,seq 用于丢弃过期响应
const JOBS = Array.from({length: 7}, () => ({ timer: null, dir: 0, seq: 0, inflight: false }));

const JOINT_NAMES = ['J1 基座回转', 'J2 大臂', 'J3 小臂', 'J4 腕转', 'J5 腕摆', 'J6 腕转', 'J7 末端'];
let lastJoints = { armleft: null, armright: null };

function buildJogTable() {
  const body = document.getElementById('jogBody');
  if (!body) return;
  body.innerHTML = JOINT_NAMES.map((nm, i) => `
    <tr data-j="${i}">
      <td>${nm}</td>
      <td class="cur" data-cur="${i}">-</td>
      <td><button class="jog-btn" data-jog="${i}" data-dir="-1">−</button></td>
      <td style="color:#4a5260">|</td>
      <td><button class="jog-btn" data-jog="${i}" data-dir="1">+</button></td>
      <td>
        <input class="jog-abs" data-abs="${i}" type="number" step="0.5" placeholder="0.0" />
        <button class="jog-goto" data-goto="${i}">→</button>
      </td>
    </tr>`).join('');

  // 按住 / 松开
  body.querySelectorAll('.jog-btn').forEach(btn => {
    const j = +btn.dataset.jog;
    const dir = +btn.dataset.dir;
    const stop = (e) => { e.preventDefault(); stopJog(j, btn); };
    btn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      btn.setPointerCapture?.(e.pointerId);   // 捕获指针,移出按钮也能收到 up
      startJog(j, dir, btn);
    });
    btn.addEventListener('pointerup', stop);
    btn.addEventListener('pointercancel', stop);
    btn.addEventListener('lostpointercapture', stop);
    // 键盘可达性:空格/回车按住同样连续点动
    btn.addEventListener('keydown', (e) => {
      if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) { e.preventDefault(); startJog(j, dir, btn); }
    });
    btn.addEventListener('keyup', (e) => {
      if (e.key === ' ' || e.key === 'Enter') stopJog(j, btn);
    });
    btn.addEventListener('blur', () => stopJog(j, btn));
  });

  // 绝对定位
  body.querySelectorAll('[data-goto]').forEach(btn => {
    btn.addEventListener('click', () => gotoJoint(+btn.dataset.goto));
  });
}

function jogParams() {
  return {
    arm: document.getElementById('jogArm').value,
    step: +document.getElementById('jogStep').value || 2,
    period: +document.getElementById('jogPeriod').value || 150,
  };
}

function startJog(j, dir, btn) {
  const st = JOBS[j];
  if (st.timer || st.starting) return;  // 已按住/正在起步,不重复起
  st.dir = dir;
  st.seq = 0;
  btn.classList.add('holding');
  const p = jogParams();
  // 丢掉后端游标,让本次按住从实时反馈起步(不会接上次按住的目标继续走)。
  // 必须等 reset 生效后再发首拍:后端起步角现在优先走 /joint_states 话题
  // 缓存(毫秒级),若 reset 尚未落库首拍就到,会拿到上一次按住的旧游标。
  st.starting = true;
  API.jogReset(p.arm).catch(() => {}).finally(() => {
    st.starting = false;
    if (!st.dir) return;                // 极短按:reset 期间已松手
    // 先立 timer 再立即发首帧(tickJog 有 !st.timer 守卫,顺序反了首帧
    // 会被吞掉白等一个周期——原版就是这个 quirk,顺带修掉)
    st.timer = setInterval(() => tickJog(j), p.period);
    tickJog(j);
  });
}

function stopJog(j, btn) {
  const st = JOBS[j];
  if (!st.timer && !st.starting) return;
  clearInterval(st.timer);
  st.timer = null;
  st.dir = 0;
  if (btn) btn.classList.remove('holding');
  // 松手即断开游标接管:下次按住从实时反馈起步,而不是接着上次累加
  try { API.jogReset(jogParams().arm).catch(() => {}); } catch {}
}

// 连续点动的节流:上一次请求还在飞就跳过本拍,避免请求堆积
function tickJog(j) {
  const st = JOBS[j];
  if (!st.timer || !st.dir || st.inflight) return;
  const p = jogParams();
  const zeroBase = document.getElementById('jogZeroOrigin').checked;
  st.inflight = true;
  const seq = ++st.seq;
  API.jointJog({
    arm: p.arm, joint: j, delta: st.dir * p.step,
    absolute: zeroBase ? 0 : null,     // 速度:后端按该臂全局速度解析
  }).then(r => {
    st.inflight = false;
    if (seq !== st.seq) return;          // 过期响应,丢弃
    const cell = document.querySelector(`[data-cur="${j}"]`);
    if (cell) cell.textContent = fmt(r.commanded_deg, 2);
    const s = document.getElementById('jogStatus');
    if (r.at_limit) s.textContent = `⚠️ J${j+1} 已达软限位 ±175°,换方向试试`;
    else {
      // 反馈来自话题缓存,偶尔缺帧时为 null(非故障):只显示命令角
      const fb = (r.actual_deg === null || r.actual_deg === undefined)
        ? '' : ` / 反馈 ${fmt(r.actual_deg,2)}° (滞后 ${fmt(r.lag_deg,1)}°)`;
      s.textContent = `J${j+1} 命令 ${fmt(r.commanded_deg,2)}°${fb} [${r.src || '?'}]`;
    }
  }).catch(e => {
    st.inflight = false;
    stopJog(j);                          // 出错立即停,避免一直刷错误
    document.getElementById('jogStatus').textContent = '点动失败: ' + e.message;
  });
}

async function gotoJoint(j) {
  const inp = document.querySelector(`[data-abs="${j}"]`);
  const v = parseFloat(inp.value);
  if (Number.isNaN(v)) { toast('请输入目标角度', 'error'); return; }
  const p = jogParams();
  try {
    const r = await API.jointJog({ arm: p.arm, joint: j, delta: 0,
                                   absolute: v });
    const cell = document.querySelector(`[data-cur="${j}"]`);
    if (cell) cell.textContent = fmt(r.commanded_deg, 2);
    document.getElementById('jogStatus').textContent =
      `J${j+1} → ${fmt(r.commanded_deg, 1)}°`;
  } catch (e) { toast('定位失败: ' + e.message, 'error'); }
}

document.getElementById('jogArm')?.addEventListener('change', syncJogFromStatus);
// 松开所有(切页 / 失焦 / 关窗)都停,避免机械臂一直走
function stopAllJogs() {
  JOBS.forEach((_, j) => stopJog(j));
  stopCartJog();
}
window.addEventListener('blur', stopAllJogs);
document.querySelectorAll('.tab').forEach(t =>
  t.addEventListener('click', stopAllJogs));

// 用 SSE 状态刷新点动表的"当前角度"列
function syncJogFromStatus() {
  const arm = document.getElementById('jogArm').value;
  const arr = lastJoints[arm];
  if (!Array.isArray(arr)) return;
  arr.slice(0, 7).forEach((v, j) => {
    const cell = document.querySelector(`[data-cur="${j}"]`);
    // 点动中不覆盖(避免和点动响应打架)
    if (cell && !JOBS[j].timer) cell.textContent = fmt(v, 2);
  });
}

// ===== 笛卡尔移动 =====
let _cartPoseBusy = false, _cartPoseLast = 0;
async function cartRefreshPose(force) {
  // 读取走 :8000 get_end_pose,DDS 风暴期 0.6~3s;连续点动每拍刷会堆积
  // 并发慢读,反而挤占同一条链路。默认 800ms 节流 + 单飞,手动刷新强制。
  const now = Date.now();
  if (!force && (_cartPoseBusy || now - _cartPoseLast < 800)) return;
  _cartPoseBusy = true; _cartPoseLast = now;
  try {
    const arm = document.getElementById('cartArm').value;
    const p = await API.cartCurrent(arm);
    document.getElementById('cartCurrentPose').textContent = fmtPoseMm(p);
  } catch (e) {
    document.getElementById('cartCurrentPose').textContent = '获取失败: ' + e.message;
  } finally {
    _cartPoseBusy = false;
  }
}
document.getElementById('cartArm').addEventListener('change', () => cartRefreshPose(true));
document.getElementById('cartRefreshPose').addEventListener('click', () => cartRefreshPose(true));

function cartParams() {
  return {
    arm: document.getElementById('cartArm').value,
    frame: document.getElementById('cartFrame').value,
    step_m: (+document.getElementById('cartStep').value || 20) / 1000,   // 输入 mm,接口用米
  };
}

// 平滑连续移动:勾选后按住方向键,按固定周期连续下发增量,松开即停。
// 后端无笛卡尔游标,每拍增量相对当时的实际位姿,因此采用「上一拍完成才发
// 下一拍」的串行节流(inflight),保证增量不叠加错位;代价是松手后最多
// 还会走完一个步距(步距越小越跟手)。旋转每拍要起 IK 子进程,周期会被
// 求解耗时自然拉长,同样成立。
const CART_JOB = { timer: null, key: null, seq: 0, inflight: false };
const CART_PERIOD_MS = 150;   // 与关节点动默认发送周期一致

function cartSmoothOn() {
  return !!document.getElementById('cartSmooth')?.checked;
}

function cartTick() {
  const job = CART_JOB;
  if (!job.timer || !job.key || job.inflight) return;
  const key = job.key;
  const sign = key.endsWith('+') ? 1 : -1;
  const axis = key.slice(0, -1);
  const isRot = axis.length === 2;
  const p = cartParams();
  const req = isRot
    ? API.cartRotate({ arm: p.arm, axis,
                       angle_deg: sign * (+document.getElementById('cartRotStep').value || 5),
                       frame: p.frame })            // 速度:后端按该臂全局速度解析
    : API.cartJog({ arm: p.arm, axis, distance: sign * p.step_m,
                    frame: p.frame, step_m: p.step_m });
  job.inflight = true;
  const seq = ++job.seq;
  req.then(() => {
    job.inflight = false;
    if (seq !== job.seq || !job.timer) return;   // 过期响应,丢弃
    cartRefreshPose();
  }).catch(e => {
    job.inflight = false;
    stopCartJog();                               // 出错立即停,避免一直刷错误
    toast((isRot ? '旋转失败: ' : '平移失败: ') + e.message, 'error');
  });
}

function startCartJog(key, btn) {
  stopCartJog();                  // 同一时间只保留一个连续任务(多指按下取后者)
  CART_JOB.key = key;
  btn.classList.add('holding');
  cartTick();                     // 立即发第一帧,按下即动
  CART_JOB.timer = setInterval(cartTick, CART_PERIOD_MS);
}

function stopCartJog() {
  if (CART_JOB.timer) clearInterval(CART_JOB.timer);
  CART_JOB.timer = null;
  CART_JOB.key = null;
  CART_JOB.seq++;                // 让在途响应过期
  document.querySelectorAll('[data-cart].holding')
    .forEach(b => b.classList.remove('holding'));
}

// 单击单步(未勾选平滑移动时的原行为)
async function cartStepOnce(key) {
  const sign = key.endsWith('+') ? 1 : -1;
  const axis = key.slice(0, -1);
  const isRot = axis.length === 2;
  const p = cartParams();
  if (isRot) {
    const step = +document.getElementById('cartRotStep').value || 5;
    try {
      await API.cartRotate({ arm: p.arm, axis, angle_deg: sign * step,
                             frame: p.frame });
      cartRefreshPose(true);
    } catch (e) { toast('旋转失败: ' + e.message, 'error'); }
  } else {
    try {
      await API.cartJog({ arm: p.arm, axis, distance: sign * p.step_m,
                          frame: p.frame, step_m: p.step_m });
      cartRefreshPose(true);
    } catch (e) { toast('平移失败: ' + e.message, 'error'); }
  }
}

document.querySelectorAll('[data-cart]').forEach(btn => {
  const key = btn.dataset.cart;
  const stop = (e) => { e.preventDefault(); stopCartJog(); };
  btn.addEventListener('pointerdown', (e) => {
    if (!cartSmoothOn()) return;             // 未勾选:走 click 单步
    e.preventDefault();
    btn.setPointerCapture?.(e.pointerId);    // 捕获指针,移出按钮也能收到 up
    startCartJog(key, btn);
  });
  btn.addEventListener('pointerup', stop);
  btn.addEventListener('pointercancel', stop);
  btn.addEventListener('lostpointercapture', stop);
  // 键盘可达性:空格/回车按住同样连续移动
  btn.addEventListener('keydown', (e) => {
    if ((e.key === ' ' || e.key === 'Enter') && !e.repeat && cartSmoothOn()) {
      e.preventDefault();
      startCartJog(key, btn);
    }
  });
  btn.addEventListener('keyup', (e) => {
    if (e.key === ' ' || e.key === 'Enter') stopCartJog();
  });
  btn.addEventListener('blur', () => stopCartJog());
  btn.addEventListener('click', () => {
    if (cartSmoothOn()) return;              // 平滑模式由 pointerdown 接管,忽略合成 click
    cartStepOnce(key);
  });
});
// 按住中途切开关:立即停,新模式下次按下生效
document.getElementById('cartSmooth')?.addEventListener('change', stopCartJog);

document.getElementById('cartGoto').addEventListener('click', async () => {
  const p = cartParams();
  const pos = [(+document.getElementById('tgtX').value) / 1000,
               (+document.getElementById('tgtY').value) / 1000,
               (+document.getElementById('tgtZ').value) / 1000];
  const rpy = [+document.getElementById('tgtR').value,
               +document.getElementById('tgtP').value,
               +document.getElementById('tgtYaw').value];
  if (pos.some(Number.isNaN)) { toast('X/Y/Z 必填', 'error'); return; }
  try {
    await API.cartMoveTo({ arm: p.arm, pos, rpy });
    toast('已下发目标位姿', 'success');
    cartRefreshPose(true);
  } catch (e) { toast('目标移动失败: ' + e.message, 'error'); }
});

document.getElementById('cartFillCurrent').addEventListener('click', async () => {
  const arm = document.getElementById('cartArm').value;
  try {
    const p = await API.cartCurrent(arm);
    const pos = p.position || p.pos || [];
    const rpy = p.rpy || [];
    if (pos[0] !== undefined) document.getElementById('tgtX').value = (pos[0] * 1000).toFixed(1);
    if (pos[1] !== undefined) document.getElementById('tgtY').value = (pos[1] * 1000).toFixed(1);
    if (pos[2] !== undefined) document.getElementById('tgtZ').value = (pos[2] * 1000).toFixed(1);
    if (rpy[0] !== undefined) document.getElementById('tgtR').value = rpy[0].toFixed(2);
    if (rpy[1] !== undefined) document.getElementById('tgtP').value = rpy[1].toFixed(2);
    if (rpy[2] !== undefined) document.getElementById('tgtYaw').value = rpy[2].toFixed(2);
  } catch (e) { toast('获取位姿失败: ' + e.message, 'error'); }
});

document.querySelectorAll('[data-grip]').forEach(btn => {
  btn.addEventListener('click', async () => {
    const arm = document.getElementById('cartArm').value;
    const pos = btn.dataset.grip === 'open'
      ? +document.getElementById('gripOpen').value
      : +document.getElementById('gripClose').value;
    const speed = +document.getElementById('gripSpeed').value || 500;
    try { await API.gripper(arm, pos, speed); toast('夹爪 ' + btn.dataset.grip, 'success'); }
    catch (e) { toast('夹爪失败: ' + e.message, 'error'); }
    refreshEffector();
  });
});

// 末端探测:各臂当前挂的执行器类型(null=机器人未检测到,按钮会失败)
const EE_NAMES = { gripper: '二指夹爪', hand: '灵巧手' };
async function refreshEffector() {
  const el = document.getElementById('gripInfo');
  if (!el) return;
  try {
    const r = await fetch('/api/effector').then(x => x.json());
    el.textContent = Object.entries(r).map(([arm, info]) => {
      const nm = arm === 'armleft' ? '左臂' : '右臂';
      if (!info.type) return `${nm}: 未检测到末端 ✗`;
      return `${nm}: ${EE_NAMES[info.type] || info.type}` +
             (info.open !== undefined && info.open !== null ? ` (开口 ${Math.round(info.open)})` : '');
    }).join(' · ');
  } catch { el.textContent = '末端状态未知(未连接?)'; }
}

// ===== 关节示教 =====
const jt = { points: [], selected: -1 };

async function jtGetJoints() {
  const arm = document.getElementById('jtArm').value;
  try {
    const r = await API.cartCurrent(arm);  // 顺带取一下
  } catch {}
  // 关节角取自 status 缓存 / 接口;这里直接另发一个 status 请求
  const s = await API.status();
  return s.joints?.[arm] || [];
}

document.getElementById('jtRecord').addEventListener('click', async () => {
  try {
    const j = await jtGetJoints();
    if (!j.length) { toast('未取到关节角', 'error'); return; }
    jt.points.push({ joints_deg: j.slice(0, 7), gripper: null, note: '' });
    jt.selected = jt.points.length - 1;
    renderJt();
  } catch (e) { toast('记录失败: ' + e.message, 'error'); }
});

document.getElementById('jtClear').addEventListener('click', () => {
  if (!jt.points.length) return;
  if (!confirm('清空所有路点?')) return;
  jt.points = []; jt.selected = -1; renderJt();
});
document.getElementById('jtUp').addEventListener('click', () => jtMove(-1));
document.getElementById('jtDown').addEventListener('click', () => jtMove(1));
document.getElementById('jtDel').addEventListener('click', () => {
  if (jt.selected < 0) return;
  jt.points.splice(jt.selected, 1);
  jt.selected = Math.min(jt.selected, jt.points.length - 1);
  renderJt();
});
function jtMove(off) {
  if (jt.selected < 0) return;
  const j = jt.selected + off;
  if (j < 0 || j >= jt.points.length) return;
  [jt.points[jt.selected], jt.points[j]] = [jt.points[j], jt.points[jt.selected]];
  jt.selected = j; renderJt();
}

function renderJt() {
  const body = document.getElementById('jtBody');
  if (!jt.points.length) {
    body.innerHTML = '<tr><td colspan="5" class="muted">暂无路点</td></tr>';
    return;
  }
  body.innerHTML = jt.points.map((p, i) => {
    const j = (p.joints_deg || []).map(v => fmt(v, 1)).join(' ');
    const g = p.gripper === null || p.gripper === undefined ? '-' : p.gripper;
    const sel = i === jt.selected ? ' class="selected"' : '';
    return `<tr${sel} data-i="${i}">
      <td>${i+1}</td>
      <td>${j}</td>
      <td>${g}</td>
      <td>${p.note || ''}</td>
      <td class="action"></td>
    </tr>`;
  }).join('');
  body.querySelectorAll('tr').forEach(tr => {
    tr.addEventListener('click', () => {
      jt.selected = +tr.dataset.i; renderJt();
    });
  });
}

document.getElementById('jtSave').addEventListener('click', async () => {
  const name = document.getElementById('jtName').value.trim();
  if (!name) { toast('工程名必填', 'error'); return; }
  try {
    await API.teachSave({
      kind: 'joint_teach', name,
      arm: document.getElementById('jtArm').value,
      points: jt.points,
    });
    toast('已保存: ' + name, 'success');
    jtRefresh();
  } catch (e) { toast('保存失败: ' + e.message, 'error'); }
});

document.getElementById('jtPlay').addEventListener('click', async () => {
  if (!jt.points.length) { toast('无路点', 'error'); return; }
  try {
    await API.teachPlayJ({
      name: document.getElementById('jtName').value.trim(),
      arm: document.getElementById('jtArm').value,
    });
    toast('回放完成', 'success');
  } catch (e) { toast('回放失败: ' + e.message, 'error'); }
});

document.getElementById('jtLoad').addEventListener('click', async () => {
  const name = document.getElementById('jtLoadSel').value;
  if (!name) { toast('请选择工程', 'error'); return; }
  try {
    const t = await API.teachLoad('joint_teach', name);
    document.getElementById('jtName').value = t.name;
    document.getElementById('jtArm').value = t.arm;
    jt.points = t.points || [];
    jt.selected = jt.points.length - 1;
    renderJt();
    document.getElementById('jtStatus').textContent =
      `已加载: ${t.name} (${jt.points.length} 路点, 创建于 ${t.created})`;
  } catch (e) { toast('加载失败: ' + e.message, 'error'); }
});

document.getElementById('jtDelFile').addEventListener('click', async () => {
  const name = document.getElementById('jtLoadSel').value;
  if (!name) { toast('请选择工程', 'error'); return; }
  if (!confirm('删除工程 ' + name + '?')) return;
  try { await API.teachDelete('joint_teach', name); toast('已删除', 'success'); jtRefresh(); }
  catch (e) { toast('删除失败: ' + e.message, 'error'); }
});

async function jtRefresh() {
  try {
    const r = await API.teachList('joint_teach');
    const sel = document.getElementById('jtLoadSel');
    sel.innerHTML = '<option value="">(加载已有工程)</option>' +
      r.items.map(it => `<option value="${it.file}">${it.name} (${it.n_points}路点)</option>`).join('');
  } catch (e) { console.warn(e); }
}
document.getElementById('jtRefresh').addEventListener('click', jtRefresh);

// ===== 笛卡尔示教 =====
const ct = { points: [], selected: -1 };

async function ctRefreshCurrent() {
  const arm = document.getElementById('ctArm').value;
  try {
    const p = await API.cartCurrent(arm);
    document.getElementById('ctCurrentPose').textContent = fmtPose(p);
  } catch (e) {
    document.getElementById('ctCurrentPose').textContent = '获取失败: ' + e.message;
  }
}
document.getElementById('ctArm').addEventListener('change', ctRefreshCurrent);

document.getElementById('ctRecord').addEventListener('click', async () => {
  const arm = document.getElementById('ctArm').value;
  try {
    const p = await API.cartCurrent(arm);
    const pos = p.position || p.pos;
    const ori = p.orientation || p.quat;
    if (!pos || !ori) { toast('末端位姿数据不完整', 'error'); return; }
    ct.points.push({ position: [...pos], orientation: [...ori],
                     gripper: null, note: '' });
    ct.selected = ct.points.length - 1;
    renderCt();
  } catch (e) { toast('记录失败: ' + e.message, 'error'); }
});

document.getElementById('ctClear').addEventListener('click', () => {
  if (!ct.points.length) return;
  if (!confirm('清空所有路点?')) return;
  ct.points = []; ct.selected = -1; renderCt();
});
document.getElementById('ctUp').addEventListener('click', () => ctMove(-1));
document.getElementById('ctDown').addEventListener('click', () => ctMove(1));
document.getElementById('ctDel').addEventListener('click', () => {
  if (ct.selected < 0) return;
  ct.points.splice(ct.selected, 1);
  ct.selected = Math.min(ct.selected, ct.points.length - 1);
  renderCt();
});
function ctMove(off) {
  if (ct.selected < 0) return;
  const j = ct.selected + off;
  if (j < 0 || j >= ct.points.length) return;
  [ct.points[ct.selected], ct.points[j]] = [ct.points[j], ct.points[ct.selected]];
  ct.selected = j; renderCt();
}

function renderCt() {
  const body = document.getElementById('ctBody');
  if (!ct.points.length) {
    body.innerHTML = '<tr><td colspan="6" class="muted">暂无路点</td></tr>';
    return;
  }
  body.innerHTML = ct.points.map((p, i) => {
    const sel = i === ct.selected ? ' class="selected"' : '';
    const pos = (p.position || []).map(v => fmt(v, 3)).join(' ');
    const ori = (p.orientation || []).map(v => fmt(v, 3)).join(' ');
    const g = p.gripper === null || p.gripper === undefined ? '-' : p.gripper;
    return `<tr${sel} data-i="${i}">
      <td>${i+1}</td>
      <td>${pos}</td>
      <td>${ori}</td>
      <td>${g}</td>
      <td>${p.note || ''}</td>
      <td class="action"></td>
    </tr>`;
  }).join('');
  body.querySelectorAll('tr').forEach(tr => {
    tr.addEventListener('click', () => { ct.selected = +tr.dataset.i; renderCt(); });
  });
}

document.getElementById('ctSave').addEventListener('click', async () => {
  const name = document.getElementById('ctName').value.trim();
  if (!name) { toast('工程名必填', 'error'); return; }
  try {
    await API.teachSave({
      kind: 'cartesian_teach', name,
      arm: document.getElementById('ctArm').value,
      points: ct.points,
    });
    toast('已保存: ' + name, 'success');
    ctRefresh();
  } catch (e) { toast('保存失败: ' + e.message, 'error'); }
});

document.getElementById('ctPlay').addEventListener('click', async () => {
  if (!ct.points.length) { toast('无路点', 'error'); return; }
  try {
    await API.teachPlayC({
      name: document.getElementById('ctName').value.trim(),
      arm: document.getElementById('ctArm').value,
    });
    toast('回放完成', 'success');
  } catch (e) { toast('回放失败: ' + e.message, 'error'); }
});

document.getElementById('ctLoad').addEventListener('click', async () => {
  const name = document.getElementById('ctLoadSel').value;
  if (!name) { toast('请选择工程', 'error'); return; }
  try {
    const t = await API.teachLoad('cartesian_teach', name);
    document.getElementById('ctName').value = t.name;
    document.getElementById('ctArm').value = t.arm;
    ct.points = t.points || [];
    ct.selected = ct.points.length - 1;
    renderCt();
    document.getElementById('ctStatus').textContent =
      `已加载: ${t.name} (${ct.points.length} 路点, 创建于 ${t.created})`;
  } catch (e) { toast('加载失败: ' + e.message, 'error'); }
});

document.getElementById('ctDelFile').addEventListener('click', async () => {
  const name = document.getElementById('ctLoadSel').value;
  if (!name) { toast('请选择工程', 'error'); return; }
  if (!confirm('删除工程 ' + name + '?')) return;
  try { await API.teachDelete('cartesian_teach', name); toast('已删除', 'success'); ctRefresh(); }
  catch (e) { toast('删除失败: ' + e.message, 'error'); }
});

async function ctRefresh() {
  try {
    const r = await API.teachList('cartesian_teach');
    const sel = document.getElementById('ctLoadSel');
    sel.innerHTML = '<option value="">(加载已有工程)</option>' +
      r.items.map(it => `<option value="${it.file}">${it.name} (${it.n_points}路点)</option>`).join('');
  } catch (e) { console.warn(e); }
}
document.getElementById('ctRefresh').addEventListener('click', ctRefresh);

// ===== 点位复现 =====
const pl = { arm: 'armleft' };

async function plRefresh() {
  const arm = document.getElementById('plArm').value;
  const list = document.getElementById('plList');
  list.innerHTML = '<li class="muted">加载中...</li>';
  try {
    const r = await API.poseList(arm);
    const names = r.names || [];
    if (!names.length) {
      list.innerHTML = '<li class="muted">该臂暂无保存点位</li>';
      if (r.warning) toast(r.warning, 'error');
      return;
    }
    list.innerHTML =
      (r.warning ? `<li class="muted warn-line">⚠ ${r.warning}</li>` : '') +
      names.map(n => `
      <li>
        <div>
          <div class="pl-name">${n}</div>
          <div class="pl-meta">arm: ${arm}</div>
        </div>
        <div class="pl-actions">
          <button data-pl-goto="${n}">▶ 直达</button>
          <button data-pl-del="${n}">删除</button>
        </div>
      </li>
    `).join('');
    list.querySelectorAll('[data-pl-goto]').forEach(b =>
      b.addEventListener('click', (e) => { e.stopPropagation(); plGoto(b.dataset.plGoto); }));
    list.querySelectorAll('[data-pl-del]').forEach(b =>
      b.addEventListener('click', (e) => { e.stopPropagation(); plDel(b.dataset.plDel); }));
    list.querySelectorAll('.pl-name').forEach(pn => {
      pn.closest('li').addEventListener('dblclick', () => plGoto(pn.textContent));
    });
    if (r.warning) toast(r.warning, 'error');
  } catch (e) { list.innerHTML = '<li class="muted">加载失败: ' + e.message + '</li>'; }
}

async function plGoto(name) {
  if (!confirm('直达点位 ' + name + '?')) return;
  const arm = document.getElementById('plArm').value;
  try { await API.poseGoto({ arm, name }); toast('已下发: ' + name, 'success'); }
  catch (e) { toast('失败: ' + e.message, 'error'); }
}

async function plDel(name) {
  if (!confirm('删除点位 ' + name + '?')) return;
  const arm = document.getElementById('plArm').value;
  try { await API.poseDelete({ arm, name }); toast('已删除', 'success'); plRefresh(); }
  catch (e) { toast('失败: ' + e.message, 'error'); }
}

document.getElementById('plArm').addEventListener('change', plRefresh);
document.getElementById('plRefresh').addEventListener('click', plRefresh);
document.getElementById('plSave').addEventListener('click', async () => {
  const arm = document.getElementById('plArm').value;
  const name = document.getElementById('plName').value.trim();
  if (!name) { toast('点位名必填', 'error'); return; }
  try { await API.poseSave({ arm, name }); toast('已保存: ' + name, 'success'); plRefresh(); }
  catch (e) { toast('保存失败: ' + e.message, 'error'); }
});

// ===== 物料检测 =====
async function pdCheck() {
  try {
    const r = await API.poseSvcHealth();
    const el = document.getElementById('pdSvcStatus');
    if (r.alive) {
      el.textContent = '运行中';
      el.className = 'badge on';
    } else {
      el.textContent = '未启动' + (r.reason ? ` (${r.reason})` : '');
      el.className = 'badge off';
    }
  } catch (e) {
    document.getElementById('pdSvcStatus').textContent = '探测失败';
  }
}

document.getElementById('pdSvcStart').addEventListener('click', async () => {
  try { await API.poseSvcStart(); toast('启动中,稍候...', 'success'); setTimeout(pdCheck, 3000); }
  catch (e) { toast('启动失败: ' + e.message, 'error'); }
});

document.getElementById('pdSvcStop').addEventListener('click', async () => {
  try { await API.poseSvcStop(); toast('已停止', 'success'); pdCheck(); }
  catch (e) { toast('停止失败: ' + e.message, 'error'); }
});

// ===== 检测模型切换(卫龙袋/海带共用,双臂流水线吸料同享) =====
let pdModelNames = [], pdModelActive = null;
async function pdModelRefresh() {
  const sel = document.getElementById('pdModel');
  const info = document.getElementById('pdModelInfo');
  let r;
  try { r = await API.poseModels(); } catch (e) { info.textContent = ''; return; }
  const models = r.models || [];
  const names = models.map(m => m.name);
  if (names.join(',') !== pdModelNames.join(',')) {   // 条目变了才重建,不打断用户选择
    sel.innerHTML = models.map(m =>
      `<option value="${m.name}">${m.label}</option>`).join('');
    pdModelNames = names;
  }
  const act = (models.find(m => m.active) || {}).name || null;
  if (act !== pdModelActive) {          // 服务端激活项变了才同步下拉框
    pdModelActive = act;
    if (act) sel.value = act;
  }
  info.textContent = r.alive
    ? `当前: ${act || r.current || '?'} (imgsz=${r.imgsz})`
    : '服务未启动,切换时会自动拉起';
}

document.getElementById('pdModelApply').addEventListener('click', async () => {
  const sel = document.getElementById('pdModel');
  const btn = document.getElementById('pdModelApply');
  if (!sel.value) { toast('没有可选模型', 'error'); return; }
  btn.disabled = true;
  toast('切换中(加载+预热 ~10s)...', 'success');
  try {
    const r = await API.poseModelSet({ name: sel.value });
    pdModelActive = sel.value;
    toast(`已切换: ${String(r.model || sel.value).split('/').pop()} (imgsz=${r.imgsz})`,
          'success');
    pdModelRefresh();
  } catch (e) {
    toast('切换失败: ' + e.message, 'error');
  } finally { btn.disabled = false; }
});
pdModelRefresh();

let pdTimer = null;
document.getElementById('pdLoop').addEventListener('change', (e) => {
  if (e.target.checked) {
    const ms = (+document.getElementById('pdInterval').value || 1.5) * 1000;
    pdTimer = setInterval(pdDetectOnce, ms);
  } else {
    clearInterval(pdTimer); pdTimer = null;
  }
});
document.getElementById('pdInterval').addEventListener('change', () => {
  if (document.getElementById('pdLoop').checked) {
    clearInterval(pdTimer);
    const ms = (+document.getElementById('pdInterval').value || 1.5) * 1000;
    pdTimer = setInterval(pdDetectOnce, ms);
  }
});

document.getElementById('pdDetect').addEventListener('click', pdDetectOnce);
async function pdDetectOnce() {
  const cam = document.getElementById('pdCam').value;
  const conf = +document.getElementById('pdConf').value || 0.25;
  try {
    const r = await API.poseDetect({ cam, conf });
    if (r.image_b64) {
      document.getElementById('pdImg').src = 'data:image/jpeg;base64,' + r.image_b64;
    }
    document.getElementById('pdJson').textContent =
      JSON.stringify(r.detections || [], null, 2);
  } catch (e) { toast('检测失败: ' + e.message, 'error'); }
}

// 启动相机后才能检测:轮询健康
setInterval(() => { pdCheck(); pdModelRefresh(); }, 5000);
pdCheck();

// ===== 一步到位(吸取) =====
let pkPolling = false;

function pkBadge(id, ok, text) {
  const el = document.getElementById(id);
  el.textContent = text;
  el.className = 'badge ' + (ok ? 'on' : 'off');
}

async function pkRefreshCfg() {
  try {
    const r = await API.pkConfigGet();
    const c = r.config || {};
    document.getElementById('pkRole').value = c.cam_role || 'left';
    document.getElementById('pkConf').value = c.conf ?? 0.5;
    document.getElementById('pkAim').value = c.aim_mode || 'bbox';
    document.getElementById('pkMotion').value = c.motion_mode || 'corridor';
    document.getElementById('pkReturn').value = c.return_mode || 'safe';
    document.getElementById('pkPrecheck').checked = c.precheck_after_scan !== false;
    document.getElementById('pkAvoidGate').checked = !!c.avoid_gate;
    document.getElementById('pkPerLayer').value = c.bags_per_layer ?? 12;
    document.getElementById('pkLayerMm').value = c.layer_mm ?? 25;
    document.getElementById('pkPress').value = c.press_mm ?? 0;
    document.getElementById('pkLift').value = c.lift_mm ?? 0;
    document.getElementById('pkPlanCap').value = c.plan_speed_cap ?? 35;
    document.getElementById('pkHold').value = c.hold_s ?? 2;
    document.getElementById('pkVacuum').value = (c.vacuum || {}).mode || 'manual';
    pkBadge('pkScanBadge', !!c.scan_pose,
            c.scan_pose ? `扫描位:${c.scan_pose.created}` : '扫描位:未示教');
    const al = c.align;
    pkBadge('pkAlignBadge', !!al,
            al ? `对准:残差(${(c.residual_mm || []).join(',')})mm` : '对准:未校正');
    const he = r.handeye || {};
    pkBadge('pkHandeyeBadge', !!he.ok, he.ok ? `手眼:${he.time || ''}` : '手眼:缺文件');
    pkHoverShow(c.hover_pose || null);
    pkAvoidShow(c.avoid_pose || null, !!c.avoid_gate);
    if (r.role_warning) {
      document.getElementById('pkScanInfo').textContent = '⚠ ' + r.role_warning;
    }
  } catch (e) { /* 配置接口异常不阻塞页面 */ }
}

document.getElementById('pkSaveCfg').addEventListener('click', async () => {
  const body = {
    cam_role: document.getElementById('pkRole').value,
    conf: +document.getElementById('pkConf').value,
    aim_mode: document.getElementById('pkAim').value,
    motion_mode: document.getElementById('pkMotion').value,
    return_mode: document.getElementById('pkReturn').value,
    precheck_after_scan: document.getElementById('pkPrecheck').checked,
    avoid_gate: document.getElementById('pkAvoidGate').checked,
    bags_per_layer: +document.getElementById('pkPerLayer').value,
    layer_mm: +document.getElementById('pkLayerMm').value,
    press_mm: +document.getElementById('pkPress').value,
    lift_mm: +document.getElementById('pkLift').value,
    plan_speed_cap: +document.getElementById('pkPlanCap').value,
    hold_s: +document.getElementById('pkHold').value,
    vacuum: { mode: document.getElementById('pkVacuum').value },
  };
  try {
    await API.pkConfigSet(body);
    toast('设置已保存', 'success');
  } catch (e) { toast('保存失败: ' + e.message, 'error'); }
});

// —— 隐藏残差微调:三连击「对准」徽章呼出(无显式入口,防随意修改)——
(function () {
  const badge = document.getElementById('pkAlignBadge');
  const panel = document.getElementById('pkResidPanel');
  if (!badge || !panel) return;
  let cur = [0, 0, 0], clicks = 0, t0 = 0;
  const render = () => panel.querySelectorAll('[data-ax]').forEach(el => {
    el.querySelector('.pk-rv').textContent =
      (+cur['xyz'.indexOf(el.dataset.ax)]).toFixed(2);
  });
  panel.querySelectorAll('.pk-rb').forEach(b =>
    b.addEventListener('click', async () => {
      const i = 'xyz'.indexOf(b.closest('[data-ax]').dataset.ax);
      cur[i] = +(cur[i] + parseFloat(b.dataset.d)).toFixed(3);
      render();
      try {
        await API.pkConfigSet({ residual_mm: cur });
        pkRefreshCfg();               // 同步徽章显示
      } catch (e) { toast('残差保存失败: ' + e.message, 'error'); }
    }));
  document.getElementById('pkResidClose').addEventListener('click',
    () => panel.style.display = 'none');
  badge.addEventListener('click', () => {
    const now = Date.now();
    clicks = now - t0 < 1200 ? clicks + 1 : 1;
    t0 = now;
    if (clicks < 3) return;
    clicks = 0;
    if (panel.style.display === 'block') { panel.style.display = 'none'; return; }
    API.pkConfigGet().then(r => { cur = r.config.residual_mm || [0, 0, 0]; render(); });
    panel.style.display = 'block';
  });
})();

document.getElementById('pkTeachScan').addEventListener('click', async () => {
  if (!confirm('把当前臂位姿存为扫描位?(不动臂)')) return;
  try {
    const r = await API.pkTeachScan();
    toast('扫描位已存: ' + r.scan_pose.created, 'success');
    pkRefreshCfg();
  } catch (e) { toast('存扫描位失败: ' + e.message, 'error'); }
});

document.getElementById('pkTeachHover').addEventListener('click', async () => {
  if (!confirm('把当前臂位姿存为吸取悬停位?(袋上方·与吸取同解枝;不动臂)')) return;
  try {
    const r = await API.pkTeachHover();
    toast('悬停位已存: ' + r.hover_pose.created, 'success');
    pkHoverShow(r.hover_pose);
  } catch (e) { toast('存悬停位失败: ' + e.message, 'error'); }
});

document.getElementById('pkHoverClear').addEventListener('click', async () => {
  if (!confirm('清除悬停位?吸取回到"扫描位直接下探"')) return;
  try {
    await API.pkHoverClear();
    toast('悬停位已清除', 'success');
    pkHoverShow(null);
  } catch (e) { toast('清除失败: ' + e.message, 'error'); }
});

document.getElementById('pkTeachAvoid').addEventListener('click', async () => {
  if (!confirm('把当前臂位姿存为吸取过渡点?(不动臂。勾选『过渡点』后: 识别完先到这里再去袋心)')) return;
  try {
    const r = await API.pkTeachAvoid();
    toast('过渡点已存: ' + r.avoid_pose.created, 'success');
    pkRefreshCfg();
  } catch (e) { toast('存过渡点失败: ' + e.message, 'error'); }
});

document.getElementById('pkAvoidClear').addEventListener('click', async () => {
  if (!confirm('清除过渡点?(吸取回到识别完直接去袋心)')) return;
  try {
    await API.pkAvoidClear();
    toast('过渡点已清除', 'success');
    pkRefreshCfg();
  } catch (e) { toast('清除失败: ' + e.message, 'error'); }
});

function pkAvoidShow(ap, on) {
  const el = document.getElementById('pkAvoidInfo');
  if (!el) return;
  if (!ap) { el.textContent = '未设过渡点'; return; }
  el.textContent = `✓ 过渡点 ${ap.created} 示教;` +
    (on ? '已开启: 只对画面靠下那排生效(过渡点→袋心,吸完退回过渡点就停;上面那排照常直接吸、回吸取位)'
        : '未勾选『过渡点』,暂不生效');
}

function pkHoverShow(hp) {
  const el = document.getElementById('pkHoverInfo');
  if (!el) return;
  el.textContent = hp
    ? `✓ 悬停位 ${hp.created} 示教;吸取: 扫描→关节回放悬停位→小行程下探`
    : '未设悬停位;已设时: 扫描→关节回放悬停位→小行程下探';
}

function pkRenderRows(rows) {
  const tb = document.querySelector('#pkBagTable tbody');
  tb.innerHTML = '';
  rows.forEach(row => {
    const tr = document.createElement('tr');
    const p = row.p_base || [];
    const mm = p.map(v => (v * 1000).toFixed(0));
    const bad = row.reachable === false;
    const state = row.reachable === true ? '✓'
      : (bad ? `<span style="color:#e05a4a" title="${row.precheck_note || ''}">⚠ 预检不可达</span>` : '—');
    // 颠倒(袋头朝下,2026-12-07): 与后端 pick_flow.bag_upside_down 同一口径
    // (袋头偏离画面上方 ≥90°;正立袋≈0°、颠倒袋≈±180°)。吸取页只标出来,不转;
    // 流水线勾了左臂『颠倒袋自动转正』才会转
    const dev = row.head_dev_deg;
    const upside = typeof dev === 'number' && Math.abs(dev) >= 90;
    const upTxt = upside
      ? ` <span style="color:#e8b04a;font-weight:600" title="袋头朝下(偏离画面上方 ${dev.toFixed(1)}°)= 头尾颠倒。吸取页只标不转;流水线勾了左臂『颠倒袋自动转正』时,这袋在 A2 点1→点2 段里只转 J7 转正">⚠ 颠倒</span>`
      : '';
    // 整箱标号: L层-位(位号按满层位置固定,右端=1);顺位 1 = 下一个该吸的袋
    const label = row.label || (`L${row.layer}-${row.slot ?? row.order}`);
    const next = row.order === 1;
    if (next) tr.className = 'pk-next';
    tr.innerHTML =
      `<td>${row.order}${next ? ' ▶' : ''}</td><td>L${row.layer}</td>` +
      `<td>${row.slot ?? '-'}</td><td><b>${label}</b></td><td>${row.cls}</td>` +
      `<td>${(row.conf ?? 0).toFixed(2)}</td><td>${row.z_mm ?? '-'}</td>` +
      `<td>(${mm[0]}, ${mm[1]}, ${mm[2]})</td>` +
      `<td class="pk-state">${state}${upTxt}</td>` +
      `<td class="action">` +
      `<button class="pk-dry" data-n="${row.order}">干跑</button> ` +
      `<button class="pk-go primary" data-n="${row.order}">吸取</button></td>`;
    tr.querySelector('.pk-dry').addEventListener('click', () => pkStart(row.order, true));
    tr.querySelector('.pk-go').addEventListener('click', () => {
      const warn = bad ? `\n⚠ 扫描后预检不可达: ${row.precheck_note || ''}(实跑会再规划一次,失败即原地停并发人工干预信号)` : '';
      if (confirm(`实吸 ${label}(顺位 ${row.order})?\n臂将直线移到袋上方并下降到位,吸完沿来路原路返回(先确认已干跑看过计划)${warn}`)) {
        pkStart(row.order, false);
      }
    });
    tb.appendChild(tr);
  });
  document.getElementById('pkBagTable').style.display = '';
}

document.getElementById('pkScan').addEventListener('click', async () => {
  const replay = !document.getElementById('pkScanNoReplay').checked;
  const info = document.getElementById('pkScanInfo');
  info.textContent = replay ? '扫描中(先回放扫描位,~10s)…' : '扫描中…';
  try {
    const r = await API.pkScan({ replay });
    pkRenderRows(r.rows || []);
    if (r.image_b64) {
      document.getElementById('pdImg').src = 'data:image/jpeg;base64,' + r.image_b64;
    }
    info.textContent = `扫描完成:${(r.rows || []).length} 袋` +
                       (r.synced === false ? '(⚠ 深度帧未同步)' : '');
    toast(`扫描到 ${(r.rows || []).length} 袋`, 'success');
  } catch (e) {
    info.textContent = '扫描失败: ' + e.message;
    toast('扫描失败: ' + e.message, 'error');
  }
});

async function pkStart(bagIndex, dryRun) {
  try {
    await API.pkStart({ bag_index: bagIndex, dry_run: dryRun });
    toast(dryRun ? `干跑 #${bagIndex} 已开始` : `吸取 #${bagIndex} 已开始`, 'success');
    pkPollStatus();
  } catch (e) { toast((dryRun ? '干跑' : '吸取') + '失败: ' + e.message, 'error'); }
}

function pkPollStatus() {
  if (pkPolling) return;
  pkPolling = true;
  const timer = setInterval(async () => {
    let s;
    try { s = await API.pkStatus(); } catch (e) { return; }
    const phaseEl = document.getElementById('pkPhase');
    const running = s.running;
    phaseEl.textContent = `${s.phase} ${s.pct ?? 0}%`;
    phaseEl.className = 'badge ' + (running ? 'warn'
      : (s.phase === 'done' ? 'on' : (s.phase === 'idle' ? 'off' : 'danger')));
    document.getElementById('pkBar').style.width = (s.pct || 0) + '%';
    const logEl = document.getElementById('pkLog');
    if (Array.isArray(s.log)) logEl.textContent = s.log.join('\n');
    if (!running) {
      clearInterval(timer);
      pkPolling = false;
      if (s.phase === 'failed') toast('吸取任务失败: ' + (s.error || ''), 'error');
      else if (s.phase === 'done') toast('任务完成 ✓', 'success');
      else if (s.phase === 'aborted') toast('已停止(段边界)', 'success');
      pkRefreshCfg();
    }
  }, 1000);
}

document.getElementById('pkStop').addEventListener('click', async () => {
  try { await API.pkStop(); toast('已请求软停', 'success'); }
  catch (e) { toast('停止失败: ' + e.message, 'error'); }
});

document.getElementById('pkReturnBtn').addEventListener('click', async () => {
  if (!confirm('从当前位一段笛卡尔直线回扫描位?(不是原路退回;臂若不在袋位,首次请低速观察)')) return;
  try {
    await API.pkReturn();
    toast('回扫描位已开始', 'success');
    pkPollStatus();
  } catch (e) { toast('回扫描位失败: ' + e.message, 'error'); }
});

document.getElementById('pkTeachAlign').addEventListener('click', async () => {
  const n = +document.getElementById('pkAlignBag').value;
  const perBag = document.getElementById('pkAlignPerBag').checked;
  if (!confirm(`校正袋 #${n}?当前臂位姿将被存为正确吸附点` +
               (perBag ? '(仅此袋)' : '(全局残差)'))) return;
  try {
    const r = await API.pkTeachAlign({ bag_order: n, per_bag_only: perBag });
    toast(`校正完成: 残差(${r.residual_mm.join(', ')})mm → ${r.stored_as}`, 'success');
    pkRefreshCfg();
  } catch (e) { toast('校正失败: ' + e.message, 'error'); }
});

// ===== 告警中心(全局横幅) =====
// 后端 alert_center.py 汇全系统的警报,两级:
//   warn  预警(黄): 提前知会,不停机、不用确认(条件解除了自动消失)—— 如"料量不够下一轮"
//   alarm 警报(红): 要人处理 —— 某袋不可达 / 没有可吸目标 / 裁剪机构·电磁阀故障 /
//         异常停线 / 启动被拦 …
// 带暂停(hold)的 alarm = 有环节正**暂停**等人工(流水线挂起,臂停在当前位): 横幅给那一步
// 专属的「继续」(重扫 / 重发这一步 / 跳过这袋 / 重新启动 …),点了才放行;暂停中不给点
// 「已处理」(那会消警但环节还在等)。alarm 级响铃(可静音),直到处理。
// 外部系统等效接口: 轮询 GET /api/alerts,处理完 POST /api/alerts/resume。
// 兼容: 服务还没重启到新版时 /api/alerts 是 404 —— 自动回退旧的 /api/intervention 与
// /api/flow/manual_check/resume(单条信号 + flow_hold 的旧字段)。这里 2s 轮询。
let ivShownId = 0;          // 横幅当前显示的信号 id(ack/继续时带上,防误清/误放行更新的信号)
let ivPollBusy = false;
let ivHold = null;          // 最近一次轮询到的、带「继续」的暂停({signal_id, label, fix, …});null=没有
let ivHasAlarm = false;     // 当前有 alarm 级警报(响铃用)
let alAudio = null;         // 响铃用的 AudioContext(第一次响时才建)
let alMuted = false;        // 静音(记在浏览器里)
try { alMuted = localStorage.getItem('tl_alert_sound') === 'off'; } catch (e) { /* 无存储: 默认开 */ }

async function alFetch() {                  // 新接口不在(404)→ 回退旧接口
  try { return await API.alGet(); } catch (e) { return API.ivGet(); }
}
async function alPost(newCall, oldCall) {   // 同上: 新接口 404 才回退,别的错误照抛
  try { return await newCall(); } catch (e) {
    if (e && e.status === 404) return oldCall();
    throw e;
  }
}
// 旧接口的形状(单条 signal + flow_hold)→ 统一成 {list: 活跃警报, held: 暂停中的环节}
function alNormalize(r) {
  r = r || {};
  // 列表的键名: /api/alerts 是 active(数组);旧接口 active 是布尔、列表在 alerts;
  // 更旧的只有单条 signal
  const list = Array.isArray(r.active) ? r.active
    : (Array.isArray(r.alerts) ? r.alerts : (r.signal ? [r.signal] : []));
  const fh = r.flow_hold;
  const held = Array.isArray(r.paused) ? r.paused : (fh ? [{
    signal_id: fh.signal_id, owner: 'flow', label: '▶ 继续(跳过这袋)',
    fix: `继续后将跳过袋 ${fh.label || '?'}(本次运行不再吸它),重新扫描后按顺序吸下一袋。`,
    waited_s: fh.waited_s }] : []);
  return { list, held };
}

function ivSubLine(s) {
  const b = s.bag || {};
  const where = [];
  if (b.layer != null) where.push(`第${b.layer}层`);
  if (b.slot != null) where.push(`第${b.slot}位`);
  const parts = [];
  if (b.label) parts.push(`袋 ${b.label}` + (where.length ? `(${where.join('')})` : ''));
  const src = { flow: '流水线', pick: '物料检测页', manual: '手动测试' }[s.source] || s.source || '-';
  parts.push(`来源:${src}`);
  if (s.reason) parts.push(`原因:${s.reason}`);
  parts.push(`时间:${s.created_at || '-'}` + (s.count > 1 ? `(第 ${s.count} 次提醒)` : '')
             + ` · 信号#${s.id}`);
  return parts.join(' | ');
}

async function ivPoll() {
  if (ivPollBusy) return;
  ivPollBusy = true;
  try {
    const { list, held } = alNormalize(await alFetch());
    const s = list[0] || null;              // 后端已按严重程度排好: 只显示最严重的一条
    ivHold = held[0] || null;
    ivHasAlarm = !!s && (s.level || 'alarm') === 'alarm';
    const el = document.getElementById('ivBanner');
    if (!s && !ivHold) {
      el.style.display = 'none';
      return;
    }
    const level = ivHasAlarm ? 'alarm' : 'warn';
    el.className = 'iv-banner ' + level;
    document.getElementById('ivIco').textContent = level === 'alarm' ? '🚨' : '⚠️';
    // 没有活跃信号却仍在挂起(信号被外部清掉了): 横幅照样要出来给「继续」
    document.getElementById('ivMsg').textContent = s
      ? (s.message || (level === 'alarm' ? '需要人工处理' : '预警'))
      : '有环节暂停中,等人工处理';
    const others = list.slice(1);
    document.getElementById('ivSub').textContent =
      (s ? ivSubLine(s) : '')
      + (ivHold ? ` | 已暂停 ${ivHold.waited_s ?? 0}s` : '')
      + (others.length ? ` | 另有 ${others.length} 条: `
           + others.map(x => (x.level === 'warn' ? '⚠ ' : '') + (x.message || '')).join(';')
           .slice(0, 200) : '');
    document.getElementById('ivResume').style.display = ivHold ? '' : 'none';
    document.getElementById('ivResume').textContent = ivHold ? (ivHold.label || '▶ 继续') : '▶ 继续';
    document.getElementById('ivResume').title = ivHold ? (ivHold.fix || '') : '';
    // 「停止」只给流水线挂起(启动被拦的"重新启动"不是流水线在跑,没有可停的)
    document.getElementById('ivStop').style.display =
      ivHold && ivHold.owner === 'flow' ? '' : 'none';
    document.getElementById('ivAck').style.display = ivHold ? 'none' : '';
    document.getElementById('ivAck').textContent = level === 'warn' ? '✔ 知道了' : '✔ 已处理';
    el.style.display = '';
    if (s && s.id !== ivShownId) {
      ivShownId = s.id;
      toast((level === 'warn' ? '' : '') + (s.message || '需要人工处理'), level === 'warn' ? '' : 'error');
    }
  } catch (e) {                                   // 轮询失败不打扰操作
  } finally {
    ivPollBusy = false;
  }
}
setInterval(ivPoll, 2000);
ivPoll();

// ---- 响铃: 有 alarm 级警报时每 4s 响一串,直到处理(预警不响) ----
function alBeep() {
  try {
    const AC = typeof window !== 'undefined' && (window.AudioContext || window.webkitAudioContext);
    if (!AC) return;                              // 不支持/非浏览器环境(离线测试)
    if (!alAudio) alAudio = new AC();
    if (alAudio.state === 'suspended') alAudio.resume();
    const t0 = alAudio.currentTime;
    for (let k = 0; k < 3; k++) {                 // 三短声
      const o = alAudio.createOscillator(), g = alAudio.createGain();
      o.type = 'square'; o.frequency.value = 880;
      g.gain.setValueAtTime(0.0001, t0 + k * 0.22);
      g.gain.exponentialRampToValueAtTime(0.10, t0 + k * 0.22 + 0.02);
      g.gain.exponentialRampToValueAtTime(0.0001, t0 + k * 0.22 + 0.15);
      o.connect(g); g.connect(alAudio.destination);
      o.start(t0 + k * 0.22); o.stop(t0 + k * 0.22 + 0.16);
    }
  } catch (e) { /* 没声卡/浏览器还没允许出声: 不打扰 */ }
}
function alSetSound(on) {
  alMuted = !on;
  try { localStorage.setItem('tl_alert_sound', on ? 'on' : 'off'); } catch (e) { /* 记不住就只管这次 */ }
  const b = document.getElementById('ivSound');
  b.textContent = on ? '🔊' : '🔇';
  b.title = on ? '警报响铃: 开(点此静音)' : '警报响铃: 已静音(点此打开)';
}
alSetSound(!alMuted);
setInterval(() => { if (ivHasAlarm && !alMuted) alBeep(); }, 4000);
if (document.addEventListener) {                 // 浏览器只允许用户点过之后出声: 首次点击解锁
  document.addEventListener('pointerdown', () => {
    try { if (alAudio && alAudio.state === 'suspended') alAudio.resume(); } catch (e) { /* ignore */ }
  }, { passive: true });
}

document.getElementById('ivSound').addEventListener('click', () => {
  const on = alMuted;                            // 当前静音 → 这次是打开
  alSetSound(on);
  if (on) alBeep();                              // 立刻响一声试铃(点击手势内才允许出声)
});

document.getElementById('ivAck').addEventListener('click', async () => {
  try {
    const r = await alPost(() => API.alAck(ivShownId ? { signal_id: ivShownId } : {}),
                           () => API.ivAck(ivShownId ? { signal_id: ivShownId } : {}));
    const cleared = Array.isArray(r.cleared) ? r.cleared.length > 0 : !!r.cleared;
    toast(cleared ? '已标记为处理完成' : (r.note || '当前无待处理警报'),
          cleared ? 'success' : '');
    if (cleared) ivShownId = 0;      // 没清掉(如暂停中不能只消警): 别清标记,否则同一条会重复弹提示
    ivPoll();
  } catch (e) { toast('清除失败: ' + e.message, 'error'); }
});

// 流水线挂起的放行: 先走告警中心(/api/alerts/resume)。它若回"流水线当前没有在等人工处理"
// 或"没有登记恢复入口"—— 横幅明明显示着在暂停,说明放行没送到真正挂着的流水线上
// (12-10 事故: 单动作试跑新建的一次性 FlowRunner 把常驻流水线的恢复入口顶掉了;
// 后端同日已修)—— 就改走直连流水线的旧接口: 那条不经登记表,一定落到常驻的流水线上。
// 服务没重启到新版之前,靠这一层「继续」也能用。
async function alResumeFlow(h) {
  let viaCenter = true, r;
  try { r = await API.alResume(h ? { signal_id: h.signal_id } : {}); }
  catch (e) {
    if (!e || e.status !== 404) throw e;           // 服务还是旧版 → 回退旧接口;别的错照抛
    viaCenter = false;
    r = await API.flManualResume(ivShownId ? { signal_id: ivShownId } : {});
  }
  if (viaCenter && !r.resumed && h && h.owner === 'flow'
      && /没有在等人工处理|没有登记恢复入口/.test(r.note || '')) {
    r = await API.flManualResume({ signal_id: h.signal_id });   // 直连常驻流水线
  }
  return r;
}

document.getElementById('ivResume').addEventListener('click', async () => {
  // 放行后臂/机构可能重新动: 先把"放行前要做什么"摆出来,确认手已离开
  const h = ivHold;
  if (h && !confirm(`${h.title ? h.title + '\n' : ''}继续?\n${h.fix || ''}\n请确认手已离开工作区、机构行程内没有异物。`)) return;
  try {
    const r = await alResumeFlow(h);
    // 「继续(重新扫描)」→ 重新扫描;「重新启动流水线」原样
    const what = ((h && h.label) || '').replace(/^▶\s*/, '').replace(/^继续\((.*)\)$/, '$1');
    toast(r.resumed ? ('已继续: ' + (what || '已放行')) : (r.note || '未放行'),
          r.resumed ? 'success' : 'error');
    if (r.resumed) ivShownId = 0;    // 被拒(机构还在动等): 警报还在,别让它重复弹提示
    ivPoll();
  } catch (e) { toast('继续失败: ' + e.message, 'error'); }
});

document.getElementById('ivStop').addEventListener('click', async () => {
  if (!confirm('停止流水线?\n挂起中的环节在当前位收尾(臂停在当前位),本次运行结束;处理完需要重新启动。')) return;
  try { toast((await API.flStop()).note || '已请求停止', 'success'); }
  catch (e) { toast('停止失败: ' + e.message, 'error'); }
});

async function ivHookRefresh() {
  try {
    const r = await API.ivGet();
    const inp = document.getElementById('ivWebhook');
    if (inp && document.activeElement !== inp) inp.value = r.webhook_url || '';
  } catch (e) { /* 配置读取失败不阻塞 */ }
}
document.getElementById('ivHookSave').addEventListener('click', async () => {
  try {
    const r = await API.ivHookSet(document.getElementById('ivWebhook').value.trim());
    toast(r.webhook_url ? 'webhook 已保存' : 'webhook 已关闭', 'success');
  } catch (e) { toast('保存失败: ' + e.message, 'error'); }
});
document.getElementById('ivHookTest').addEventListener('click', async () => {
  try {
    await API.ivTest();
    toast('测试警报已发出', 'success');
    ivPoll();
  } catch (e) { toast('发送失败: ' + e.message, 'error'); }
});
ivHookRefresh();

// 深度健康徽章轮询(5s; 只有会话启动后才有数据)
setInterval(async () => {
  try {
    const h = await API.pkDepthHealth();
    const el = document.getElementById('pkDepthBadge');
    if (h.running) {
      el.textContent = `深度:${h.role}${h.lease ? '' : '(无租约)'} ` +
                       `彩${h.color_age_s ?? '-'}s/深${h.depth_age_s ?? '-'}s`;
      el.className = 'badge ' + (h.lease && h.color_age_s !== null && h.color_age_s < 3
        ? 'on' : 'warn');
    } else {
      el.textContent = '深度:未启动';
      el.className = 'badge off';
    }
  } catch (e) { /* ignore */ }
}, 5000);

pkRefreshCfg();
pkPollStatus();      // 页面加载即拉一次(可能上次任务还在)

// ===== Camera =====
const camImgs = {}, camMeta = {};
let camMetaTimer = null;   // 帧来源/分辨率指示刷新
document.querySelectorAll('.cam-cell').forEach(cell => {
  camImgs[cell.dataset.cam] = cell.querySelector('.cam-img');
  camMeta[cell.dataset.cam] = cell.querySelector('.cam-meta');
});
document.getElementById('btnCamApply').addEventListener('click', applyCam);
document.getElementById('btnCamSnap').addEventListener('click', async () => {
  const cam = document.querySelector('.cam:checked')?.value || 'left';
  try {
    const r = await fetch(API.camSnapUrl(cam));
    if (!r.ok) throw new Error(await r.text());
    const blob = await r.blob();
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url; a.download = `${cam}_${Date.now()}.jpg`;
    a.click(); URL.revokeObjectURL(url);
    toast('已保存抓拍', 'success');
  } catch (e) { toast('抓拍失败: ' + e.message, 'error'); }
});

async function applyCam() {
  const fps = Math.max(1, Math.min(20, +document.getElementById('camFps').value || 8));
  const checked = [...document.querySelectorAll('.cam:checked')].map(c => c.value);
  await stopAllCameras();
  for (const cam of checked) {
    try {
      await API.camStart(cam, Math.round(1000 / fps));
      camImgs[cam].src = API.camStreamUrl(cam, fps);
      camMeta[cam].textContent = `${cam}: 拉流中 (fps=${fps})`;
    } catch (e) { camMeta[cam].textContent = `${cam}: 启动失败 - ${e.message}`; }
  }
  document.getElementById('camInfo').textContent =
    checked.length ? `已启动 ${checked.join('/')} @ ${fps}fps` : '全部停止';
  // 帧来源指示:ros=ROS 话题原生(无畸变) / none=无信号占位(桥接无帧)
  clearInterval(camMetaTimer);
  camMetaTimer = setInterval(refreshCamMeta, 2000);
  refreshCamMeta();
}
async function refreshCamMeta() {
  try {
    const m = await API.cameraMeta();
    for (const [cam, info] of Object.entries(m.cams || {})) {
      if (!camMeta[cam] || !info.ts) continue;
      const res = info.w ? ` ${info.w}×${info.h}` : '';
      const src = info.src === 'ros' ? 'ROS原生'
                : info.src === 'none' ? '无信号' : info.src;
      camMeta[cam].textContent =
        `${cam}: ${src}${res} ${info.kb || '?'}KB` +
        (info.fps !== undefined ? ` 话题${info.fps}fps` : '');
    }
    if (m.bridge === false) {
      document.getElementById('camInfo').textContent +=
        ' ⚠ 相机桥接未运行,正在自动拉起,画面为无信号占位';
    }
  } catch {}
}
async function stopAllCameras() {
  clearInterval(camMetaTimer);
  camMetaTimer = null;
  for (const cam of ['left', 'head', 'right']) {
    try { await API.camStop(cam); } catch {}
    camImgs[cam].src = '';
    camMeta[cam].textContent = '';
  }
}

// ===== Chassis =====
const $chStatus = document.getElementById('chStatus');
const $mapImg = document.getElementById('mapImg');

document.getElementById('btnChConn').addEventListener('click', async () => {
  const host = document.getElementById('chassisHost').value.trim();
  const port = +document.getElementById('chassisPort').value || 14444;
  if (!host) { toast('请输入底盘 IP', 'error'); return; }
  try {
    await API.chConn(host, port);
    $chStatus.textContent = '已连接';
    $chStatus.className = 'badge on';
    toast('底盘已连接', 'success');
    localStorage.setItem('chassisHost', host);
    localStorage.setItem('chassisPort', String(port));
    startChassisLoop();
    refreshMap();
  } catch (e) { toast('底盘连接失败: ' + e.message, 'error'); }
});
document.getElementById('btnChDisc').addEventListener('click', async () => {
  try { await API.chDisc(); } catch {}
  $chStatus.textContent = '未连接';
  $chStatus.className = 'badge off';
  $mapImg.src = '';
  chMapInfo = null;
  $mapOverlay.getContext('2d').clearRect(0, 0, $mapOverlay.width, $mapOverlay.height);
  stopChassisLoop();
});
document.getElementById('btnChCancel').addEventListener('click', async () => {
  if (tuActive()) {   // 协作在跑/暂停: 整个协作暂停(裸取消只会让行驶停在半路)
    try { const r = await API.tuPause(); toast(r.note || '已请求暂停协作', 'success'); }
    catch (e) { toast('暂停协作失败: ' + e.message, 'error'); }
    return;
  }
  if (patrolRunning) {   // 巡逻在跑则整个停下(否则取消动作会被当成该段完成跳下一点)
    try { await API.chPatrolStop(); } catch {}
    toast('巡逻已停止', 'success');
    return;
  }
  try { await API.chCancel(); toast('已取消动作', 'success'); }
  catch (e) { toast('取消失败: ' + e.message, 'error'); }
});
document.getElementById('btnChRefreshMap').addEventListener('click', () => refreshMap(true));
// ---- 自动重定位(RecoverLocalizationAction,12-02):🔄 按钮 + 进度/结果回显 ----
// 真机实测(Hermes 5.2.1):静止重定位(车不动)在当前位置 ±2m 的"可信区域"里 0.7s 成功;
// "原地旋转"本机固件不转、动作一直挂着;做不成时底盘也不按超时结束 → 后端
// slamtec_client.relocalize_blocking 到时替它取消。所以这里只负责下发,进度/结果统一由
// 底盘页 1s 轮询 /api/chassis/relocalize/status 渲染 —— 手动按钮、协作到站、导航到达
// 重定位站都走这一条。(更早之前下发的 ManualRelocalizationAction 是要人推车的
// "推车重定位",按了不动是对的,已不再用。)底盘报"定位质量低"时会把这个动作以
// unhealthy 拒掉(12-07 真机实测),后端会先重置定位状态再重试一次,成功时结果里带 reset_done。
let chRelocSeen = '';          // 已回显过的那一次(t0):进行中/结果各只处理一次
function chRelocResultText(s) {
  const sec = `${s.seconds ?? '?'}s`;
  const q0 = s.quality_before, q1 = s.quality_after;
  const quality = (q0 == null && q1 == null) ? '' : ` · 定位质量 ${q0 ?? '?'}→${q1 ?? '?'}(0~100)`;
  const moved = (s.shift_cm == null || s.dyaw_deg == null) ? ''
    : ` · 位置修正 ${s.shift_cm}cm / ${s.dyaw_deg}°`;
  const from = (s.source && s.source !== '手动') ? `[${s.source}] ` : '';
  const reason = String(s.reason || '');
  const retried = s.reset_done ? '(底盘先报定位异常,重置定位状态后重试才成功)' : '';
  if (s.running) {
    const late = (s.timeout_s != null && s.seconds > s.timeout_s + 60) ? ' ⚠ 已超出预期时长,状态可能已失效' : '';
    return `⏳ ${from}自动重定位进行中 ${sec}${s.stage ? ' · ' + s.stage : ''}${late}(要停请点 ⏹ 取消动作)`;
  }
  if (s.ok) return { text: `✅ ${from}重定位成功 · 用时 ${sec}${quality}${moved}${retried}`, toast: ['重定位成功', 'success'] };
  if (s.timed_out) return { text: `⏱ ${from}重定位超时: 底盘 ${s.timeout_s}s 内没完成,已取消 —— 当前位置附近在地图里匹配不上(车不在可信区域里,或周围环境和地图差太远);确认车的实际位置后用 📍 手动重定位`, toast: ['重定位超时,已取消', 'error'] };
  if (s.lost) return { text: `⚠ ${from}底盘查不到该动作(底盘重启过),结果未知`, toast: ['重定位结果未知', 'info'] };
  if (/协作已暂停\/终止/.test(reason)) return { text: `⏸ ${from}协作暂停/终止,重定位随之取消 · ${sec}`, toast: ['重定位已随协作暂停取消', 'info'] };
  if (/取消/.test(reason)) return { text: `⏹ ${from}重定位已取消 · ${sec}${quality}${moved}`, toast: ['重定位已取消', 'info'] };
  return { text: `❌ ${from}重定位失败: ${reason || '未知原因'} · ${sec}${quality}${moved}`, toast: ['重定位失败', 'error'] };
}
function renderRelocStatus(s) {
  if (!s || (s.action_id == null && !s.running && s.source == null)) return;   // 还没发起过
  const line = document.getElementById('chRelocLine');
  document.getElementById('btnChRelocalize').disabled = !!s.running;
  if (s.running) {
    line.textContent = chRelocResultText(s);
    chRelocSeen = `run:${s.t0}`;                 // 这一次的"结果"还没回显过
    return;
  }
  const key = `done:${s.t0}`;
  if (chRelocSeen === key) return;               // 每个结果只回显一次
  chRelocSeen = key;
  const r = chRelocResultText(s);
  line.textContent = r.text;
  // 刚结束的才弹提示;打开页面/重连时回显的是旧结果,只更新文字不打扰
  const fresh = s.t0 != null && Math.abs(Date.now() / 1000 - (s.t0 + (s.seconds || 0))) < 60;
  if (fresh) toast(r.toast[0], r.toast[1]);
}
document.getElementById('btnChRelocalize').addEventListener('click', async () => {
  const line = document.getElementById('chRelocLine');
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  if (patrolRunning) { toast('巡逻运行中,请先停止巡逻再重定位', 'error'); return; }
  const rotate = document.getElementById('chRelocMode').value === 'rotate';
  const half = Math.max(0, Math.min(30, +document.getElementById('chRelocArea').value || 0));
  const timeoutS = Math.max(5, Math.min(120, +document.getElementById('chRelocTimeout').value || 20));
  const what = rotate ? '机器人将原地旋转(本机底盘实测不转,会一直等到超时)' : '机器人原地不动,用当前激光重新匹配地图';
  const where = half > 0 ? `当前位置 ±${half}m` : '全图';
  if (!confirm(`自动重定位(${where},超时 ${timeoutS}s):${what}。确认执行?`)) return;
  try {
    await API.chRelocalize(rotate, timeoutS, half);
    line.textContent = '⏳ 已下发自动重定位,等待底盘…';
    toast('已下发自动重定位', 'success');
  } catch (e) {
    line.textContent = '❌ 下发失败: ' + e.message;
    toast('自动重定位失败: ' + e.message, 'error');
  }
});
document.getElementById('btnChMapSave').addEventListener('click', async () => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  if (!confirm('把当前地图保存为设备 stcm(会覆盖上次保存的版本,含禁止区域)?')) return;
  try { await API.chMapSave(); toast('地图已保存到设备', 'success'); }
  catch (e) { toast('保存失败: ' + e.message, 'error'); }
});
document.getElementById('btnChMapReload').addEventListener('click', async () => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  if (!confirm('用设备里的 stcm 覆盖当前地图(RoboStudio 建的图+禁止区域)?定位以重载后的图为准')) return;
  try { await API.chMapReload(); toast('已重载,正在刷新地图…', 'success'); refreshMap(true); }
  catch (e) { toast('重载失败: ' + e.message, 'error'); }
});
let chMapModeOn = false;
document.getElementById('btnChMapMode').addEventListener('click', async () => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  const to = !chMapModeOn;
  if (!confirm(to ? '开启建图模式:之后遥控/导航移动会持续更新运行时地图(改完记得保存 stcm,否则重启丢失)?'
                  : '关闭建图模式?')) return;
  try {
    await API.chMapping(to);
    chMapModeOn = to;
    document.getElementById('btnChMapMode').textContent = `🗺 建图模式: ${to ? '开' : '关'}`;
    toast(to ? '建图模式已开启,开始遥控走一圈,完成后保存地图' : '建图模式已关闭', 'success');
  } catch (e) { toast('建图模式切换失败: ' + e.message, 'error'); }
});

// ===== 巡逻队列(循环跑点,后端任务驱动,关浏览器也继续) =====
let patrolQueue = [];
let patrolRunning = false;
function renderPatrolQueue() {
  const box = document.getElementById('patrolQueue');
  box.innerHTML = '';
  if (!patrolQueue.length) {
    box.innerHTML = '<p class="hint">队列为空:从上方星标入队或加当前位姿</p>';
    return;
  }
  patrolQueue.forEach((p, i) => {
    const row = document.createElement('div');
    row.className = 'poi-row';
    const lbl = document.createElement('span');
    lbl.style.flex = '1';
    lbl.textContent = `${i + 1}. ${p.name} (${fmt(p.x, 2)}, ${fmt(p.y, 2)})${p.yaw != null ? ' ↣' + fmt(p.yaw, 2) : ''}${p.nav_mode === 0 ? ' 🗺️单独自动' : ''}`;
    row.appendChild(lbl);
    const mk = (txt, fn, dis, title) => {
      const b = document.createElement('button');
      b.textContent = txt; b.disabled = patrolRunning || dis;
      if (title) b.title = title;
      b.addEventListener('click', fn);
      row.appendChild(b);
    };
    mk(p.nav_mode === 0 ? '🗺️自动' : '🛤️跟随', () => {
      if (patrolQueue[i].nav_mode === 0) delete patrolQueue[i].nav_mode;   // 跟随队列设置
      else patrolQueue[i].nav_mode = 0;                                    // 此点单独自动导航
      renderPatrolQueue();
    }, false, p.nav_mode === 0 ? '此点单独走自动导航(不走轨道)' : '此点跟随队列导航设置,点击改为单独自动');
    mk(p.navMode === 0 ? '🗺️自动' : '跟随', () => {   // 单点导航方式:跟随队列设置 / 自动导航
      p.navMode = (p.navMode === 0) ? null : 0;
      renderPatrolQueue();
    }, false);
    mk('▲', () => { if (i > 0) { [patrolQueue[i - 1], patrolQueue[i]] = [patrolQueue[i], patrolQueue[i - 1]]; renderPatrolQueue(); } }, i === 0);
    mk('▼', () => { if (i < patrolQueue.length - 1) { [patrolQueue[i + 1], patrolQueue[i]] = [patrolQueue[i], patrolQueue[i + 1]]; renderPatrolQueue(); } }, i === patrolQueue.length - 1);
    mk('✖', () => { patrolQueue.splice(i, 1); renderPatrolQueue(); });
    box.appendChild(row);
  });
}
function patrolPoiName(poi) {
  return (poi.metadata?.display_name || poi.id.slice(0, 6)).trim();
}
document.getElementById('btnPatrolAddPoi').addEventListener('click', () => {
  const sel = document.getElementById('patrolPoiSel');
  const poi = (chPoisList || []).find(p => p.id === sel.value);
  if (!poi) { toast('没有可选星标(先连接/刷新地图)', 'error'); return; }
  patrolQueue.push({ name: patrolPoiName(poi), x: poi.pose.x, y: poi.pose.y, yaw: poi.pose.yaw });
  renderPatrolQueue();
});
document.getElementById('btnPatrolAddPose').addEventListener('click', () => {
  if (!chLastPose) { toast('还没有位姿数据', 'error'); return; }
  const name = prompt('点位名称:', `P${patrolQueue.length + 1}`);
  if (name === null) return;
  patrolQueue.push({ name: name.trim() || `P${patrolQueue.length + 1}`,
                     x: +chLastPose.x.toFixed(3), y: +chLastPose.y.toFixed(3),
                     yaw: +chLastPose.yaw.toFixed(3) });
  renderPatrolQueue();
});
document.getElementById('btnPatrolStart').addEventListener('click', async () => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  if (!patrolQueue.length) { toast('队列为空', 'error'); return; }
  if (patrolRunning) { toast('巡逻已在运行', 'error'); return; }
  const rounds = Math.max(0, parseInt(document.getElementById('patrolRounds').value, 10) || 0);
  const pause = Math.max(0, parseFloat(document.getElementById('patrolPause').value) || 0);
  const timeout = Math.max(10, parseInt(document.getElementById('patrolTimeout').value, 10) || 300);
  const seq = patrolQueue.map(p => p.name + (p.navMode === 0 ? '(自动)' : '')).join(' → ');
  const points = patrolQueue.map(p => {
    const q = { ...p, yaw: chYawFor(p.name, p.yaw) };
    if (p.navMode != null) q.nav_mode = p.navMode;   // 点级导航方式覆盖
    return q;
  });
  const navMode = chNavModeVal();
  const speedR = chSpeedRatioVal();
  const slowC = chSlowCfg();
  const viaNote = (navMode ? `\n🛤️ ${chNavModeLabel()}:按底盘虚拟轨道贴线走` : '') + (speedR < 1 ? `\n🐢 速度比例 ${Math.round(speedR*100)}%` : '')
    + (slowC ? `\n🐌 到点减速:离点 ${slowC.dist}m 内降到 ${slowC.speed}m/s(每段)` : '');
  const solo = patrolQueue.filter(p => p.nav_mode === 0).map(p => p.name);
  const soloNote = solo.length ? `\n🗺️ 单独自动(不走轨道): ${solo.join('、')}` : '';
  if (!confirm(`开始循环巡逻:\n${seq}${viaNote}${soloNote}\n轮数 ${rounds === 0 ? '无限' : rounds},轮间等 ${pause}s,单段超时 ${timeout}s\n(后端执行,关浏览器也会继续;随时⏹停止)`)) return;
  try {
    const r = await API.chPatrolStart({ points, rounds, nav_mode: navMode, speed_ratio: speedR,
                                          slowdown: !!slowC, slow_dist: slowC ? slowC.dist : 0.5,
                                          slow_speed: slowC ? slowC.speed : 0.2,
                                          round_pause_s: pause, leg_timeout_s: timeout });
    toast(`巡逻已启动(${r.points} 点,日志 ${r.log_file})`, 'success');
    renderPatrolQueue();
  } catch (e) { toast('启动失败: ' + e.message, 'error'); }
});
document.getElementById('btnPatrolStop').addEventListener('click', async () => {
  if (!confirm('停止巡逻并取消当前动作?')) return;
  try { await API.chPatrolStop(); toast('已停止', 'success'); }
  catch (e) { toast('停止失败: ' + e.message, 'error'); }
});
function renderPatrolStatus(s) {
  const wasRunning = patrolRunning;
  patrolRunning = !!s.running;
  if (wasRunning !== patrolRunning) renderPatrolQueue();   // 运行态切换队列可编辑性
  const el = document.getElementById('patrolStatus');
  if (!s.running) {
    el.textContent = s.last_error
      ? `⚠ ${s.last_error}(巡逻已停)`
      : (s.rounds_done ? `已完成 ${s.rounds_done} 轮 · 日志 ${s.log_file || ''}` : '未运行');
    if (wasRunning) {           // 刚结束:刷新日志列表 + 提示
      document.getElementById('btnPatrolRefreshLogs').click();
      toast(s.last_error ? '巡逻中止: ' + s.last_error : '巡逻结束', s.last_error ? 'error' : 'success');
      renderPatrolQueue();      // 解除队列编辑禁用
    }
  } else {
    el.textContent = `第 ${s.cur_round}${s.rounds ? '/' + s.rounds : ''} 轮 · 第 ${s.cur_idx}/${s.points_n} 点「${s.cur_pt}」` +
      (s.nav_mode ? ` · 🛤️${['', '停等', '绕行', '忽略动障'][s.nav_mode] || s.nav_mode}` : '') +
      (s.cur_leg_elapsed_s != null ? ` · 本段 ${s.cur_leg_elapsed_s}s` : '') +
      ` · 日志 ${s.log_file}`;
  }
  const live = document.getElementById('patrolLive');
  const rows = s.recent || [];
  if (rows.length) {
    live.innerHTML = '<table>' +
      '<tr><th>轮</th><th>#</th><th>点位</th><th>出发</th><th>到达</th><th>耗时</th><th>结果</th></tr>' +
      rows.slice(-12).reverse().map(r =>
        `<tr><td>${r['轮次']}</td><td>${r['序号'] || ''}</td><td>${r['点位']}</td>` +
        `<td>${r['出发']}</td><td>${r['到达']}</td><td>${r['耗时s']}s</td>` +
        `<td>${r['结果'] === 'ok' ? '✓' : r['结果']}</td></tr>`).join('') + '</table>';
  }
}
function renderPatrolLogs(files) {
  const box = document.getElementById('patrolLogs');
  box.innerHTML = files.length
    ? files.map(f => `<div><a href="/api/chassis/patrol/logs/download?file=${encodeURIComponent(f.name)}" download>${f.name}</a> <span class="hint">${f.mtime} · ${f.size}B</span></div>`).join('')
    : '<p class="hint">暂无日志文件</p>';
}
document.getElementById('btnPatrolRefreshLogs').addEventListener('click', () => {
  API.chPatrolLogs().then(d => renderPatrolLogs(d.files || [])).catch(() => {});
});
// 详情展开时拉一次日志列表
function patrolInitLogs() {
  const d = document.getElementById('patrolLogs').closest('details');
  if (d) d.addEventListener('toggle', () => { if (d.open) document.getElementById('btnPatrolRefreshLogs').click(); });
  document.getElementById('btnPatrolRefreshLogs').click();
}
patrolInitLogs();
// 导航模式(0 自动规划 / 1 沿轨停等 / 2 沿轨绕行),选择持久化
const chNavModeVal = () => {
  const sel = document.getElementById('chNavMode');
  return sel ? (parseInt(sel.value, 10) || 0) : 0;
};
const chNavModeLabel = () => ['', '沿轨·停等', '沿轨·绕行', '沿轨·忽略动障直行'][chNavModeVal()] || '';
const chSpeedRatioVal = () => {
  const sel = document.getElementById('chSpeedRatio');
  return sel ? (parseFloat(sel.value) || 1) : 1;
};
const chSlowCfg = () => {                 // 到点减速配置;关=返回 null
  const on = document.getElementById('chSlowDown');
  if (!on || !on.checked) return null;
  const d = document.getElementById('chSlowDist'), v = document.getElementById('chSlowSpeed');
  return { dist: Math.max(0.05, Math.min(3, parseFloat(d?.value) || 0.5)),
           speed: Math.max(0.05, Math.min(1, parseFloat(v?.value) || 0.2)) };
};
const chSlowTag = () => { const c = chSlowCfg(); return c ? ` · 到点减速(${c.dist}m→${c.speed}m/s)` : ''; };
const chUpNoYawOn = () => !!(document.getElementById('chUpNoYaw')?.checked);
const chYawFor = (name, yaw) =>
  (chUpNoYawOn() && typeof name === 'string' && /^up/i.test(name)) ? null : yaw;

// 单次导航选方式:全局沿轨开着时,点前往弹三选(沿轨/自动导航/取消),别的点仍沿轨
function chNavPick(title, onGo) {
  const ov = document.createElement('div');
  ov.style.cssText = 'position:fixed;inset:0;background:rgba(0,0,0,.45);z-index:9999;display:flex;align-items:center;justify-content:center';
  const box = document.createElement('div');
  box.style.cssText = 'background:#262d3d;color:#e8eaf0;border-radius:10px;padding:16px 18px;min-width:300px;box-shadow:0 8px 30px rgba(0,0,0,.5);font-size:14px';
  box.innerHTML = `<div style="margin-bottom:12px;font-weight:600">${title}</div>`;
  const mkBtn = (txt, sub, primary, fn) => {
    const b = document.createElement('button');
    b.style.cssText = `display:block;width:100%;margin:6px 0;padding:9px 12px;border-radius:7px;border:1px solid ${primary ? '#3d7eff' : '#4a5468'};background:${primary ? '#2b5bc7' : '#333b4d'};color:#fff;cursor:pointer;text-align:left`;
    b.innerHTML = `<div>${txt}</div>${sub ? `<div style="font-size:12px;opacity:.75;margin-top:2px">${sub}</div>` : ''}`;
    b.addEventListener('click', () => { ov.remove(); fn(); });
    box.appendChild(b);
    return b;
  };
  mkBtn(`🛤️ 沿轨前往 · ${chNavModeLabel()}`, '按全局设置走虚拟轨道', true, () => onGo(chNavModeVal(), `沿轨·${chNavModeLabel()}`));
  mkBtn('🗺️ 自动导航(自由规划)', '本次不走轨道,规划器直接找路进点', false, () => onGo(0, '自动导航'));
  mkBtn('取消', '', false, () => {});
  ov.addEventListener('click', (e) => { if (e.target === ov) ov.remove(); });
  ov.appendChild(box);
  document.body.appendChild(ov);
}

{
  const sel = document.getElementById('chNavMode');
  if (sel) {
    sel.value = localStorage.getItem('chNavMode') || '0';
    sel.addEventListener('change', () => localStorage.setItem('chNavMode', sel.value));
  const cb = document.getElementById('chUpNoYaw');
  if (cb) {
    cb.checked = localStorage.getItem('chUpNoYaw') === '1';
    cb.addEventListener('change', () => localStorage.setItem('chUpNoYaw', cb.checked ? '1' : '0'));
  }
  const spd = document.getElementById('chSpeedRatio');
  if (spd) {
    spd.value = localStorage.getItem('chSpeedRatio') || '1';
    spd.addEventListener('change', () => localStorage.setItem('chSpeedRatio', spd.value));
  }
  const sOn = document.getElementById('chSlowDown');
  const sD = document.getElementById('chSlowDist'), sV = document.getElementById('chSlowSpeed');
  if (sOn && sD && sV) {
    sOn.checked = localStorage.getItem('chSlowDown') === '1';
    sD.value = localStorage.getItem('chSlowDist') || '0.5';
    sV.value = localStorage.getItem('chSlowSpeed') || '0.2';
    const slowSync = () => {           // 同步到底盘流水线协作页(两页共用这组设置)
      localStorage.setItem('chSlowDown', sOn.checked ? '1' : '0');
      localStorage.setItem('chSlowDist', sD.value);
      localStorage.setItem('chSlowSpeed', sV.value);
      // 协作运行/暂停中: 表单锁着(只读), 不动它 —— 下次启动时这组值随请求带上
      if (typeof tuActive === 'function' && tuActive()) return;
      const tOn = document.getElementById('tuSlowDown');
      const tD = document.getElementById('tuSlowDist');
      const tV = document.getElementById('tuSlowSpeed');
      if (!tOn || !tD || !tV) return;
      tOn.checked = sOn.checked; tD.value = sD.value; tV.value = sV.value;
      if (typeof tuSettingsChanged === 'function') tuSettingsChanged();   // 落盘+校验
    };
    sOn.addEventListener('change', slowSync);
    sD.addEventListener('change', slowSync);
    sV.addEventListener('change', slowSync);
  }
  }
}
document.getElementById('btnChMove').addEventListener('click', async () => {
  const x = parseFloat(document.getElementById('mvX').value);
  const y = parseFloat(document.getElementById('mvY').value);
  const yaw = document.getElementById('mvYaw').value;
  if (Number.isNaN(x) || Number.isNaN(y)) { toast('请输入 X/Y', 'error'); return; }
  try { await API.chMoveTo(x, y, yaw === '' ? null : parseFloat(yaw), true, chNavModeVal(), chSpeedRatioVal(), chSlowCfg()); toast('已下发导航' + (chNavModeVal() ? `(${chNavModeLabel()})` : '') + ` ${Math.round(chSpeedRatioVal()*100)}%速` + chSlowTag(), 'success'); }
  catch (e) { toast('导航失败: ' + e.message, 'error'); }
});
document.getElementById('btnChSpeedSet').addEventListener('click', async () => {
  const v = parseFloat(document.getElementById('chMaxSpeed').value);
  if (Number.isNaN(v)) { toast('请输入速度', 'error'); return; }
  if (v < 0.05 || v > 3.0) { toast('速度须在 0.05~3.0 m/s', 'error'); return; }
  if (!confirm(`把导航最大速度设为 ${v} m/s?\n(影响所有导航/沿轨/巡逻,即时生效)`)) return;
  try {
    const r = await API.chMaxSpeedSet(v);
    toast(`已生效: ${r.max_moving_speed} m/s`, 'success');
  } catch (e) { toast('设置失败: ' + e.message, 'error'); }
});
document.getElementById('btnChRot').addEventListener('click', async () => {
  const a = parseFloat(document.getElementById('rotAng').value);
  if (Number.isNaN(a)) { toast('请输入角度', 'error'); return; }
  try { await API.chRotate(a); toast('已下发旋转', 'success'); }
  catch (e) { toast('旋转失败: ' + e.message, 'error'); }
});
document.getElementById('btnChHome').addEventListener('click', async () => {
  const dock = document.getElementById('dockCheck').checked;
  try { await API.chHome(dock); toast('已下发回桩', 'success'); }
  catch (e) { toast('回桩失败: ' + e.message, 'error'); }
});
document.querySelectorAll('.joystick button').forEach(btn => {
  btn.addEventListener('click', async () => {
    const dir = parseInt(btn.dataset.dir, 10);
    const dur = parseInt(document.getElementById('jsDur').value, 10) || 500;
    try { await API.chJoystick(dir, dur); }
    catch (e) { toast('遥控失败: ' + e.message, 'error'); }
  });
});

// 地图元数据(后端 /api/chassis/map_info),用于世界坐标 ↔ 图片像素换算
let chMapInfo = null;
const $mapOverlay = document.getElementById('mapOverlay');

function sizeMapOverlay() {
  if ($mapImg.clientWidth) {
    $mapOverlay.width = $mapImg.clientWidth;
    $mapOverlay.height = $mapImg.clientHeight;
  }
}
window.addEventListener('resize', sizeMapOverlay);

// 世界坐标 → 叠加层像素(数据第 0 行 = 最高 y,与 img 渲染方向一致)
function chWorldToPx(wx, wy) {
  const s = $mapOverlay.width / chMapInfo.xsize;
  return [(wx - chMapInfo.x0) / chMapInfo.resolution * s,
          (chMapInfo.ysize - (wy - chMapInfo.y0) / chMapInfo.resolution) * s];
}

// 底盘工件层:禁行带(红) / 虚拟轨道(青) / 点位标注 — 数据来自 /api/chassis/artifacts
function drawChassisArtifacts(ctx) {
  if (!chArtifacts) return;
  // 到站重定位的可信区域(橙色虚线框):协作页「到站重定位」选的那一站周围
  const rz = chArtifacts.reloc_zone;
  if (rz && rz.width) {
    const [ax, ay] = chWorldToPx(rz.x, rz.y);
    const [bx, by] = chWorldToPx(rz.x + rz.width, rz.y + rz.height);
    const x = Math.min(ax, bx), y = Math.min(ay, by), w = Math.abs(bx - ax), h = Math.abs(by - ay);
    ctx.save();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = 'rgba(255,152,48,0.95)';
    ctx.lineWidth = 2;
    ctx.strokeRect(x, y, w, h);
    ctx.setLineDash([]);
    ctx.fillStyle = 'rgba(255,152,48,0.10)';
    ctx.fillRect(x, y, w, h);
    ctx.font = '11px sans-serif';
    ctx.fillStyle = '#ff9830';
    ctx.fillText(`重定位区 ${rz.name} ±${rz.half_m}m`, x + 4, y + 13);
    ctx.restore();
  }
  // 禁行带(带状:中轴 start→end + half_width)
  for (const z of (chArtifacts.forbidden || [])) {
    const a = z.area; if (!a || !a.start || !a.end) continue;
    const dx = a.end.x - a.start.x, dy = a.end.y - a.start.y;
    const L = Math.hypot(dx, dy) || 1;
    const nx = -dy / L * a.half_width, ny = dx / L * a.half_width;
    const [ax, ay] = chWorldToPx(a.start.x + nx, a.start.y + ny);
    const [bx, by] = chWorldToPx(a.end.x + nx, a.end.y + ny);
    const [cx, cy] = chWorldToPx(a.end.x - nx, a.end.y - ny);
    const [dx2, dy2] = chWorldToPx(a.start.x - nx, a.start.y - ny);
    ctx.beginPath();
    ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.lineTo(cx, cy); ctx.lineTo(dx2, dy2);
    ctx.closePath();
    ctx.fillStyle = 'rgba(224,72,62,0.15)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(224,72,62,0.55)';
    ctx.lineWidth = 1;
    ctx.stroke();
  }
  // 虚拟轨道
  ctx.strokeStyle = 'rgba(46,204,160,0.75)';
  ctx.lineWidth = 3;
  for (const t of (chArtifacts.tracks || [])) {
    if (!t.start || !t.end) continue;
    const [ax, ay] = chWorldToPx(t.start.x, t.start.y);
    const [bx, by] = chWorldToPx(t.end.x, t.end.y);
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
  }
  // 点位标注
  for (const poi of (chArtifacts.pois || [])) {
    const ps = poi.pose; if (!ps) continue;
    const name = poi.metadata?.display_name || poi.id.slice(0, 4);
    const [x, y] = chWorldToPx(ps.x, ps.y);
    ctx.fillStyle = '#f5c542';
    ctx.beginPath(); ctx.arc(x, y, 3, 0, Math.PI * 2); ctx.fill();
    // 朝向短线(带 yaw 的点位)
    if (typeof ps.yaw === 'number' && Math.abs(ps.yaw) > 0.01) {
      ctx.strokeStyle = '#f5c542'; ctx.lineWidth = 1.2;
      ctx.beginPath(); ctx.moveTo(x, y);
      ctx.lineTo(x + Math.cos(-ps.yaw) * 9, y + Math.sin(-ps.yaw) * 9); ctx.stroke();
    }
    ctx.font = '10px sans-serif';
    ctx.fillStyle = 'rgba(0,0,0,0.75)';
    ctx.fillText(name, x + 5, y - 4);
    ctx.fillStyle = '#f5c542';
    ctx.fillText(name, x + 4, y - 5);
  }
}

function drawChassisOverlay(p, laser) {
  if (!chMapInfo || !$mapOverlay.width) return;
  const ctx = $mapOverlay.getContext('2d');
  ctx.clearRect(0, 0, $mapOverlay.width, $mapOverlay.height);
  drawChassisArtifacts(ctx);
  // 激光点(角度相对机器人正前方,逆时针为正)
  ctx.fillStyle = '#2f7fe0';
  const cy = Math.cos(p.yaw), sy = Math.sin(p.yaw);
  for (const pt of (laser.laser_points || [])) {
    if (pt.valid === false) continue;
    const lx = pt.distance * Math.cos(pt.angle), ly = pt.distance * Math.sin(pt.angle);
    const [sx, syp] = chWorldToPx(p.x + lx * cy - ly * sy, p.y + lx * sy + ly * cy);
    ctx.fillRect(sx - 1, syp - 1, 2.2, 2.2);
  }
  // 机器人位姿箭头(屏幕 y 向下,朝向角取反)
  const [rx, ry] = chWorldToPx(p.x, p.y);
  // 轨迹尾:走过的路径(验证是否沿 RoboStudio 轨道走)
  if (chTrail.length > 1) {
    ctx.strokeStyle = 'rgba(77,210,255,0.85)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    chTrail.forEach((t, i) => {
      const [tx, ty] = chWorldToPx(t.x, t.y);
      i ? ctx.lineTo(tx, ty) : ctx.moveTo(tx, ty);
    });
    ctx.stroke();
  }
  ctx.save();
  ctx.translate(rx, ry);
  ctx.rotate(-p.yaw);
  ctx.fillStyle = '#e0483e';
  ctx.beginPath();
  ctx.moveTo(10, 0); ctx.lineTo(-7, 6); ctx.lineTo(-7, -6); ctx.closePath(); ctx.fill();
  ctx.restore();
  // RoboStudio 点位标记(绿点+名称)
  ctx.font = 'bold 12px sans-serif';
  ctx.textBaseline = 'middle';
  for (const poi of chPoisList) {
    const name = poi.metadata?.display_name || poi.id.slice(0, 6);
    const [mx, my] = chWorldToPx(poi.pose.x, poi.pose.y);
    ctx.fillStyle = '#2ecc71';
    ctx.beginPath(); ctx.arc(mx, my, 5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#d8ffe8';
    ctx.fillText(name, mx + 8, my);
  }
  // 充电桩标记(紫方块+⚡)
  for (const dock of chDocksList) {
    const [mx, my] = chWorldToPx(dock.pose.x, dock.pose.y);
    ctx.fillStyle = '#b06ee0';
    ctx.fillRect(mx - 5, my - 5, 10, 10);
    ctx.fillStyle = '#f2e2ff';
    ctx.fillText('⚡桩', mx + 8, my);
  }
}

// 重定位模式:点击地图把机器人当前位置标到点击处(朝向保持当前值)
let chRelocMode = false;
let chLastPose = null;
// 轨迹尾:导航时走过的路径(>5cm 才记,上限 3000 点)
let chTrail = [];
let chTrailOn = true;
document.getElementById('btnChTrail').addEventListener('click', () => {
  chTrailOn = !chTrailOn;
  document.getElementById('btnChTrail').textContent = `🧵 轨迹尾:${chTrailOn ? '开' : '关'}`;
});
document.getElementById('btnChTrailClear').addEventListener('click', () => { chTrail = []; });
const $btnChReloc = document.getElementById('btnChReloc');
$btnChReloc.addEventListener('click', () => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  chRelocMode = !chRelocMode;
  $btnChReloc.classList.toggle('primary', chRelocMode);
  $btnChReloc.textContent = chRelocMode ? '📍 点击地图设定位置(取消)' : '📍 重定位';
  if (chRelocMode) toast('请点击地图上机器人实际所在的位置', 'info');
});

$mapImg.addEventListener('click', async (e) => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  if (!chMapInfo) { toast('地图未加载', 'error'); return; }
  const rect = $mapImg.getBoundingClientRect();
  const u = (e.clientX - rect.left) / rect.width;
  const v = (e.clientY - rect.top) / rect.height;
  const x = +(chMapInfo.x0 + u * chMapInfo.xsize * chMapInfo.resolution).toFixed(2);
  const y = +(chMapInfo.y0 + (1 - v) * chMapInfo.ysize * chMapInfo.resolution).toFixed(2);
  if (chRelocMode) {
    const yaw = chLastPose ? chLastPose.yaw : 0;
    if (!confirm(`把机器人当前位置设为 (${x}, ${y}),朝向保持 ${fmt(yaw, 2)} rad?`)) return;
    try {
      await API.chSetPose(x, y, yaw);
      toast('已重定位', 'success');
      chRelocMode = false;
      $btnChReloc.classList.remove('primary');
      $btnChReloc.textContent = '📍 重定位';
    } catch (err) { toast('重定位失败: ' + err.message, 'error'); }
    return;
  }
  const fire = async (mode, label) => {
    try { await API.chMoveTo(x, y, null, true, mode, chSpeedRatioVal(), chSlowCfg()); toast('已下发导航' + (label ? `(${label})` : '') + ` ${Math.round(chSpeedRatioVal()*100)}%速` + chSlowTag(), 'success'); }
    catch (err) { toast('导航失败: ' + err.message, 'error'); }
  };
  if (!chNavModeVal()) {
    if (!confirm(`导航到 (${x}, ${y})?`)) return;
    await fire(0, '');
    return;
  }
  chNavPick(`导航到 (${x}, ${y})`, fire);   // 沿轨进不去的点,选自动导航
});

async function refreshMap(force = false) {
  if (!$chStatus.classList.contains('on')) return;
  try {
    chMapInfo = await fetch('/api/chassis/map_info').then(r => r.json());
    const blob = await API.chMap(force);
    if ($mapImg.src) URL.revokeObjectURL($mapImg.src);
    $mapImg.src = URL.createObjectURL(blob);
    $mapImg.onload = sizeMapOverlay;
  } catch (e) { console.warn('地图加载失败:', e); }
  API.chPois().then(d => { chPoisList = d.pois || []; renderPoiList(); })
    .catch(() => {});
  API.chDocks().then(d => { chDocksList = d.docks || []; }).catch(() => {});
  API.chArtifacts().then(d => { chArtifacts = d; }).catch(() => {});
  API.chMaxSpeedGet().then(d => { document.getElementById('chMaxSpeed').value = d.max_moving_speed; })
    .catch(() => {});
}

let chPoisList = [];
let chArtifacts = null;   // {tracks, forbidden, pois, reloc_zone} 底盘工件(RoboStudio 导入)+ 重定位可信区域
let chDocksList = [];
function renderPoiList() {
  const box = document.getElementById('poiList');
  box.innerHTML = '';
  // 巡逻入队下拉同步
  const pSel = document.getElementById('patrolPoiSel');
  if (pSel) {
    pSel.innerHTML = '';
    if (!chPoisList.length) {
      pSel.innerHTML = '<option value="">(无星标)</option>';
    } else {
      for (const poi of chPoisList) {
        const o = document.createElement('option');
        o.value = poi.id;
        o.textContent = `${patrolPoiName(poi)} (${fmt(poi.pose.x, 2)},${fmt(poi.pose.y, 2)})`;
        pSel.appendChild(o);
      }
    }
  }
  if (!chPoisList.length) {
    box.innerHTML = '<p class="hint">无点位(可在下方新建或导入 CSV)</p>';
    return;
  }
  for (const poi of chPoisList) {
    const name = poi.metadata?.display_name || poi.id.slice(0, 6);
    const { x, y, yaw } = poi.pose;
    const row = document.createElement('div');
    row.className = 'poi-row';
    const go = document.createElement('button');
    go.textContent = `🎯 ${name}  (${fmt(x, 2)}, ${fmt(y, 2)})`;
    go.title = `导航到 ${name}: x=${fmt(x,2)} y=${fmt(y,2)} yaw=${fmt(yaw,2)}`;
    go.addEventListener('click', async () => {
      const fire = async (mode, label) => {
        try {
          await API.chMoveTo(x, y, chYawFor(name, yaw), true, mode, chSpeedRatioVal(), chSlowCfg());
          toast(`已导航到 ${name}` + (chYawFor(name, yaw) === null ? '(不带朝向)' : '') + ` ${Math.round(chSpeedRatioVal()*100)}%速${label ? ` · ${label}` : ''}` + chSlowTag(), 'success');
        } catch (e) { toast('导航失败: ' + e.message, 'error'); }
      };
      const tip = `(${fmt(x, 2)}, ${fmt(y, 2)}, 朝向 ${fmt(yaw, 2)} rad)`;
      if (!chNavModeVal()) {
        if (!confirm(`导航到点位「${name}」${tip}?`)) return;
        await fire(0, '');
        return;
      }
      chNavPick(`前往点位「${name}」${tip}`, fire);   // 沿轨进不去的点,选自动导航
    });
    const ed = document.createElement('button');
    ed.textContent = '✏️';
    ed.title = `编辑 ${name}`;
    ed.addEventListener('click', () => openPoiEditor(poi));
    const del = document.createElement('button');
    del.textContent = '🗑';
    del.title = `删除 ${name}`;
    del.addEventListener('click', async () => {
      if (!confirm(`删除点位「${name}」(设备侧删除,RoboStudio 里也会消失)?`)) return;
      try { await API.chPoisDelete(poi.id); toast('已删除', 'success'); refreshPois(); }
      catch (e) { toast('删除失败: ' + e.message, 'error'); }
    });
    row.append(go, ed, del);
    box.appendChild(row);
  }
}
function refreshPois() {
  API.chPois().then(d => {
    chPoisList = d.pois || [];
    renderPoiList();
    const sel = document.getElementById('patrolPoiSel');
    if (sel) sel.innerHTML = chPoisList.map(p =>
      `<option value="${p.id}">${patrolPoiName(p)} (${fmt(p.pose.x, 2)},${fmt(p.pose.y, 2)})</option>`).join('')
      || '<option value="">(无星标)</option>';
  }).catch(() => {});
}

// ----- 点位 编辑/新建 -----
let poiEditId = null;
function openPoiEditor(poi) {
  poiEditId = poi ? poi.id : null;
  document.getElementById('poiEditForm').style.display = '';
  document.getElementById('poiName').value = poi ? (poi.metadata?.display_name || '') : '';
  document.getElementById('poiX').value = poi ? poi.pose.x : '';
  document.getElementById('poiY').value = poi ? poi.pose.y : '';
  document.getElementById('poiYaw').value = poi ? poi.pose.yaw : '';
  document.getElementById('poiName').focus();
}
document.getElementById('btnPoiNew').addEventListener('click', () => {
  if (!$chStatus.classList.contains('on')) { toast('底盘未连接', 'error'); return; }
  openPoiEditor(null);
});
document.getElementById('btnPoiCancelEdit').addEventListener('click', () => {
  document.getElementById('poiEditForm').style.display = 'none';
  poiEditId = null;
});
document.getElementById('btnPoiSave').addEventListener('click', async () => {
  const name = document.getElementById('poiName').value.trim();
  const x = parseFloat(document.getElementById('poiX').value);
  const y = parseFloat(document.getElementById('poiY').value);
  const yawS = document.getElementById('poiYaw').value;
  if (!name) { toast('名称不能为空', 'error'); return; }
  if (Number.isNaN(x) || Number.isNaN(y)) { toast('请输入 X/Y', 'error'); return; }
  const yaw = yawS === '' ? null : parseFloat(yawS);
  try {
    const r = poiEditId ? await API.chPoisEdit(poiEditId, name, x, y, yaw)
                        : await API.chPoisAdd(name, x, y, yaw);
    if (!r.verified) toast(`已写入但坐标未生效(读回 ${fmt(r.pose?.x ?? 0, 2)},${fmt(r.pose?.y ?? 0, 2)})——固件可能忽略坐标,先别导航,把现象发我`, 'error');
    else toast(`点位「${name}」已保存 ✓`, 'success');
    document.getElementById('poiEditForm').style.display = 'none';
    poiEditId = null;
    refreshPois();
  } catch (e) { toast('保存失败: ' + e.message, 'error'); }
});

// ----- 点位 CSV 导入 -----
let csvRows = null;      // 解析后的原始行(含表头)
let csvData = [];        // 按当前映射组好的 [{name,x,y,yaw}]
let csvMap = {};         // {name,x,y,yaw} → 列号
const isNum = s => s !== '' && !isNaN(s);
function sniffDelim(text) {
  const head = text.split(/\r?\n/)[0] || '';
  return [',', ';', '\t'].map(d => ({ d, n: head.split(d).length }))
    .sort((a, b) => b.n - a.n)[0].d;
}
function guessCsvMap(rows, hasHeader) {
  const head = hasHeader ? rows[0] : [];
  const find = pats => head.findIndex(c => pats.some(p => c.toLowerCase().includes(p)));
  const map = {
    name: find(['name', '名称', '名', '标记', 'label']),
    x: head.findIndex(c => /^x$/i.test(c) || /横|pos.*x/i.test(c)),
    y: head.findIndex(c => /^y$/i.test(c) || /纵|pos.*y/i.test(c)),
    yaw: head.findIndex(c => /yaw|朝向|角度|θ|theta|heading/i.test(c)),
  };
  // 兜底:数据行的数字列按顺序当 x,y,yaw;唯一的非数字列当名称
  const sample = (hasHeader ? rows[1] : rows[0]) || [];
  const numCols = sample.map((c, i) => isNum(c) ? i : -1).filter(i => i >= 0);
  if (map.x < 0 && numCols.length >= 1) map.x = numCols[0];
  if (map.y < 0 && numCols.length >= 2) map.y = numCols[1];
  if (map.yaw < 0 && numCols.length >= 3) map.yaw = numCols[2];
  if (map.name < 0) {
    const txtCol = sample.findIndex(c => !isNum(c));
    map.name = txtCol >= 0 ? txtCol : -1;
  }
  return map;
}
function rebuildCsvData() {
  const hasHeader = csvRows.hasHeader;
  const dataRows = hasHeader ? csvRows.rows.slice(1) : csvRows.rows;
  csvData = [];
  let degNote = false;
  for (const cells of dataRows) {
    if (!cells.length || cells.every(c => c === '')) continue;
    const gx = parseFloat(cells[csvMap.x]);
    const gy = parseFloat(cells[csvMap.y]);
    if (Number.isNaN(gx) || Number.isNaN(gy)) continue;
    let yaw = csvMap.yaw >= 0 ? parseFloat(cells[csvMap.yaw]) : NaN;
    if (Number.isNaN(yaw)) yaw = null;
    else if (Math.abs(yaw) > 6.2832) { yaw = +(yaw * Math.PI / 180).toFixed(4); degNote = true; }
    let name = csvMap.name >= 0 ? cells[csvMap.name] : '';
    if (!name) name = `点${csvData.length + 1}`;
    csvData.push({ name, x: gx, y: gy, yaw });
  }
  return degNote;
}
function renderCsvPreview(degNote) {
  const box = document.getElementById('poiCsvPreview');
  if (!csvData.length) {
    box.innerHTML = '<p class="hint">没解析出有效行:检查分隔符/列</p>';
    document.getElementById('btnPoiImport').disabled = true;
    return;
  }
  const hasHeader = csvRows.hasHeader;
  const colName = i => i < 0 ? '(无)' : (hasHeader ? (csvRows.rows[0][i] || `#${i}`) : `第${i + 1}列`);
  const sel = key => {
    const s = document.createElement('select');
    s.innerHTML = '<option value="-1">(无)</option>' +
      csvRows.rows[0].map((_, i) => `<option value="${i}">${i + 1}: ${colName(i)}</option>`).join('');
    s.value = String(csvMap[key]);
    s.addEventListener('change', () => {
      csvMap[key] = parseInt(s.value, 10);
      renderCsvPreview(rebuildCsvData());
    });
    return s;
  };
  box.innerHTML = '';
  const mapRow = document.createElement('div');
  mapRow.className = 'poi-row';
  for (const [k, label] of [['name', '名称'], ['x', 'X'], ['y', 'Y'], ['yaw', 'Yaw']]) {
    const wrap = document.createElement('label');
    wrap.append(label + ' ', sel(k));
    mapRow.appendChild(wrap);
  }
  box.appendChild(mapRow);
  const tbl = document.createElement('table');
  tbl.style.width = '100%';
  tbl.innerHTML = '<tr><th>名称</th><th>X</th><th>Y</th><th>Yaw</th></tr>' +
    csvData.slice(0, 8).map(d =>
      `<tr><td>${d.name}</td><td>${fmt(d.x, 2)}</td><td>${fmt(d.y, 2)}</td>` +
      `<td>${d.yaw === null ? '-' : fmt(d.yaw, 3)}</td></tr>`).join('') +
    (csvData.length > 8 ? `<tr><td colspan="4">…共 ${csvData.length} 行</td></tr>` : '');
  box.appendChild(tbl);
  if (degNote) {
    const p = document.createElement('p');
    p.className = 'hint';
    p.textContent = 'Yaw 超 ±6.28,按角度值自动转成了弧度';
    box.appendChild(p);
  }
  const btn = document.getElementById('btnPoiImport');
  btn.disabled = false;
  btn.textContent = `导入 ${csvData.length} 个点位`;
}
document.getElementById('btnPoiParse').addEventListener('click', async () => {
  const file = document.getElementById('poiCsvFile').files[0];
  let text = document.getElementById('poiCsvText').value;
  if (file) text = await file.text();
  text = (text || '').trim();
  if (!text) { toast('先选 CSV 文件或粘贴内容', 'error'); return; }
  const delim = sniffDelim(text);
  const rows = text.split(/\r?\n/).filter(l => l.trim())
    .map(l => l.split(delim).map(c => c.trim().replace(/^"|"$/g, '')));
  if (rows.length < 1 || rows[0].length < 2) { toast('解析失败:列数太少', 'error'); return; }
  // 首行 ≥3 个纯数字 → 无表头;否则当表头
  const numericHead = rows[0].filter(isNum).length;
  const hasHeader = numericHead < Math.min(3, rows[0].length);
  csvRows = { rows, hasHeader };
  csvMap = guessCsvMap(rows, hasHeader);
  renderCsvPreview(rebuildCsvData());
});
document.getElementById('btnPoiImport').addEventListener('click', async () => {
  if (!csvData.length) return;
  if (!confirm(`把 ${csvData.length} 个点位写入底盘(设备侧保存,RoboStudio 同步可见)?`)) return;
  try {
    const r = await API.chPoisImport(csvData);
    const fail = r.results.filter(x => !x.ok);
    if (r.unverified_count)
      toast(`导入 ${r.ok_count}/${r.total},但 ${r.unverified_count} 个坐标未生效(疑似落在 0,0)——先别导航,把现象发我`, 'error');
    else if (fail.length)
      toast(`导入 ${r.ok_count}/${r.total}(失败: ${fail.map(f => f.name).join('、')})`, 'error');
    else toast(`全部 ${r.ok_count} 个点位导入成功 ✓`, 'success');
    refreshPois();
  } catch (e) { toast('导入失败: ' + e.message, 'error'); }
});

let chTimer = null;
let chSlowTick = 0;
const ACTION_STATUS = { 0: '新建', 1: '执行中', 2: '等待', 3: '暂停', 4: '结束' };
const ACTION_NAME = { RecoverLocalization: '重定位', ManualRelocalization: '推车重定位' };
function startChassisLoop() {
  stopChassisLoop();
  chSlowTick = 0;
  chTimer = setInterval(async () => {
    try {
      const p = await API.chPose();
      const l = await API.chLaser();
      if (p && typeof p === 'object') {
        if (typeof p.x === 'number') chLastPose = p;
        if (chTrailOn && typeof p.x === 'number') {
          const last = chTrail[chTrail.length - 1];
          if (!last || Math.hypot(p.x - last.x, p.y - last.y) > 0.05) {
            chTrail.push({ x: p.x, y: p.y });
            if (chTrail.length > 3000) chTrail.shift();
          }
        }
        document.getElementById('poseLine').textContent =
          `x=${fmt(p.x, 2)} y=${fmt(p.y, 2)} yaw=${fmt(p.yaw, 3)}`;
        drawChassisOverlay(p, l);
      }
      document.getElementById('laserCount').textContent = (l.laser_points || []).length;
    } catch {}
    // 当前动作(1s)与电量/健康(5s)
    API.chActionCur().then(d => {
      const a = d.action;
      if (!a) {
        document.getElementById('actionLine').textContent = '空闲';
        return;
      }
      const raw = (a.action_name || '').split('.').pop().replace(/Action$/, '');
      const name = ACTION_NAME[raw] || raw || ('#' + a.action_id);
      const st = a.state?.status ?? a.status;
      document.getElementById('actionLine').textContent =
        `${name} ${ACTION_STATUS[st] ?? st ?? ''}`;
    }).catch(() => {});
    // 自动重定位的进度/结果(1s):🔄 按钮、协作到站、导航到达重定位站都显示在「定位与地图」那一行
    API.chRelocStatus().then(renderRelocStatus).catch(() => {});
    // 巡逻状态(2s;结束后 renderPatrolStatus 内会刷新日志列表)
    if (chSlowTick % 2 === 0)
      API.chPatrolStatus().then(renderPatrolStatus).catch(() => {});
    if (++chSlowTick % 5 === 1) {
      API.chPower().then(p => {
        let s = `${p.batteryPercentage ?? '?'}%`;
        if (p.isCharging) s += ' ⚡充电中';
        else if (p.dockingStatus && p.dockingStatus !== 'undocked') s += ` (${p.dockingStatus})`;
        document.getElementById('battLine').textContent = s;
      }).catch(() => {});
      API.chHealth().then(h => {
        const el = document.getElementById('healthLine');
        if (h.hasFatal) { el.textContent = '⛔严重故障'; el.style.color = '#ff6b6b'; }
        else if (h.hasError) { el.textContent = '❌有错误'; el.style.color = '#ff6b6b'; }
        else if (h.hasWarning) { el.textContent = '⚠有告警'; el.style.color = '#ffd24d'; }
        else {
          el.textContent = '正常';
          el.style.color = h.hasLidarDisconnected ? '#ff6b6b' : '';
          if (h.hasLidarDisconnected) el.textContent = '正常(激光断连)';
        }
      }).catch(() => {});
    }
  }, 1000);
}
function stopChassisLoop() { if (chTimer) { clearInterval(chTimer); chTimer = null; } }

const savedChHost = localStorage.getItem('chassisHost');
const savedChPort = localStorage.getItem('chassisPort');
if (savedChHost) document.getElementById('chassisHost').value = savedChHost;
if (savedChPort) document.getElementById('chassisPort').value = savedChPort;

// ===== 双臂流水线 =====
let flCfg = null;
let flPolling = false;
// (PBVS 分隔行不再写死在 A1/B1/B3 之后: 位置随 方案形态 × 闸门模式 × 各站启用
//  现算,见 flGateSeps —— 流水线3 的 PBVS 已挪到启动处,旧的逐站提示是错的)
// 左臂 A1 之前的视觉吸取序列(全自动,无需示教;渲染在动作列表最顶部 —— 经典流程)
const FL_PICK_STEPS = [
  ['① 物料检测', '回扫描位 → 取帧 → YOLO+深度 → 基座系定位/分层,选最高层队首'],
  ['② 移到物料上方+下降', '路径沿用『物料检测』页设置: 一键直达=一段直线(不可达自动退分段走廊)/ 分段走廊=升越顶→转姿态→水平→降'],
  ['③ 下压', '沿吸嘴轴向(工具Z+)压入 press_mm(页面设置 0 则跳过)'],
  ['④ 吸取', '保持窗口内人工接真空(方式沿用『物料检测』页设置)'],
  ['⑤ 上抬', '吸着袋后沿下压的反方向(吸嘴轴向上)抬起『物料检测』页的"上抬mm"(0 则跳过);抬过之后回程从抬起点出发,不回降袋面'],
  ['⑥ 原路退回', '吸完沿下探来路逆序退回扫描位,A1 再接管(『物料检测』页『返回』选"吸完不动"则跳过,A1 直接从袋位接管)'],
];
// 流水线3(裁剪)的视觉吸取: A1 到位后才开始、不回扫描位(A1 末点就是吸取悬停位)
// —— 夹在 A1 与 A2 之间,每轮 2 次。行格式见 flAutoBox 的 lines。
const FL_PICK_STEPS_CUT = [
  ['时机', 'A1 到位后开始,每轮 2 次(第①摞、第②摞)'],
  ['① 物料检测', '原位稳一稳后直接取帧 → YOLO+深度 → 基座系定位/分层,选最高层队首(没检到目标/取帧出错 = 暂停等补料或修相机,处理后「继续」重扫;料量不够本轮/本次运行所需 = 黄色预警,不暂停)'],
  ['② 移到物料上方+下降', '路径沿用『物料检测』页设置: 一键直达=一段直线(不可达自动退分段走廊)/ 分段走廊=升越顶→转姿态→水平→降'],
  ['③ 下压', '沿吸嘴轴向(工具Z+)压入 press_mm(页面设置 0 则跳过)'],
  ['④ 吸取', '真空方式沿用『物料检测』页设置'],
  ['⑤ 上抬', '吸着袋后沿下压的反方向(吸嘴轴向上)抬起『物料检测』页的"上抬mm"(0 则跳过);抬过之后回程从抬起点出发,不回降袋面'],
  ['⑥ 原路退回', '吸完沿下探来路逆序退回 A1 末点(筐外的固定姿态),A2 从这里接管(『物料检测』页『返回』选"吸完不动"则不退,A2 直接从袋位接管)'],
  ['↓ 吸住后', '进入示教动作 A2'],
];
// 运行徽章的 phase → 中文标签(左臂吸取子步 + 示教动作 + 等待)
const FL_PHASE_LABEL = {
  scan: '① 物料检测', pick_hover: '② 移到物料上方', pick_descend: '③ 下降',
  pick_press: '③ 下压', pick_grab: '④ 吸取·真空窗口',
  pick_lift: '⑤ 吸完上抬', pick_retreat: '⑥ 原路退回吸取位',
  A1_transfer: 'A1 转移', A2_place: 'A2 放中间件',
  B0_pre: 'B0 预备', B1_approach: 'B1 到中间件', B2_pick: 'B2 取料',
  B3_transfer: 'B3 转移料仓', B4_place: 'B4 放料仓', B5_extra: 'B5 附加',
  gate_align: 'PBVS对准·中间件', gate_align2: 'PBVS对准·料仓',
  pbvs_goto_obs: '启动PBVS·回观察位',
  wait_pbvs_cal: '等右臂校准完(校准期间左臂不动)',
  wait_pbvs_share: '等右臂校准完(沿用右臂启动误差)',
  wait_manual_check: '等人工确认(袋不可达·已暂停)', rescan: '人工确认后重扫',
  wait_no_target: '等补料(无可吸目标·已暂停)', wait_alert: '等人工处理故障(已暂停)',
  wait_empty: '等中间件空', wait_filled: '等中间件有料', wait_center: '等中心区空闲',
  idle: '空闲', aborted: '已软停', failed: '失败',
};

function flBadge(el, ok, text) {
  el.textContent = text;
  el.className = 'badge ' + (ok ? 'on' : 'off');
}

async function flRefresh() {
  try { flRender(await API.flConfigGet()); }
  catch (e) { toast('读取流水线配置失败: ' + e.message, 'error'); }
}

function flRender(r) {
  flCfg = r;
  // 流水线方案下拉(多方案独立保存,切换即载入)
  if (r.flows) {
    const sel = document.getElementById('flFlowSel');
    sel.innerHTML = r.flows.list.map(f =>
      `<option value="${f.name.replace(/"/g, '&quot;')}"` +
      `${f.name === r.flows.active ? ' selected' : ''}>` +
      `${f.name.replace(/</g, '&lt;')}(${f.saved_at})</option>`).join('');
  }
  const heL = r.handeye.armleft, heR = r.handeye.armright;
  flBadge(document.getElementById('flHeLeft'), heL.ok,
          '左臂手眼:' + (heL.ok ? '已标定' : '缺失'));
  flBadge(document.getElementById('flHeRight'), heR.ok,
          '右臂手眼:' + (heR.ok ? '已标定' : (heR.hint || '缺失')));
  flBadge(document.getElementById('flPickPose'), r.pick_scan_pose,
          '左臂扫描位:' + (r.pick_scan_pose ? '已示教' : '未示教'));
  const ul = document.getElementById('flReady');
  const miss = r.readiness.missing || [], warn = r.readiness.warnings || [];
  ul.innerHTML = (miss.length || warn.length)
    ? [...miss.map(m => `⛔ ${m}`), ...warn.map(m => `⚠ ${m}`)]
        .map(s => `<li>${s}</li>`).join('')
    : '<li>✅ 全部就绪,可启动</li>';
  const g = r.config.gate;
  document.getElementById('flGateMode').value = g.mode;
  document.getElementById('flTolXY').value = g.tol_xy_mm;
  document.getElementById('flTolZ').value = g.tol_z_mm;
  document.getElementById('flMaxCorr').value = g.max_corr_mm;
  if (g.tol_yaw_deg != null) document.getElementById('flTolYaw').value = g.tol_yaw_deg;
  if (g.max_corr_deg != null) document.getElementById('flMaxCorrDeg').value = g.max_corr_deg;
  document.getElementById('flIter').value = g.iterations;
  document.getElementById('flFrames').value = g.frames;
  document.getElementById('flShareStartup').checked = !!g.share_startup;
  document.getElementById('flLeftWaitCal').checked = !!g.left_wait_cal;
  document.getElementById('flLeftCalSpeed').value = g.left_cal_speed_pct ?? 0;
  document.getElementById('flRotProp').checked = g.rot_propagate !== false;
  document.getElementById('flIgnoreY').checked = !!g.ignore_y;
  document.getElementById('flRotAxis').value = g.rot_axis || 'any';
  document.getElementById('flRotMin').value = g.rot_min_deg ?? 0.5;
  const la = r.config.arms.armleft.align, ra = r.config.arms.armright;
  document.getElementById('flEnL').checked = la.enabled !== false;
  document.getElementById('flSkipPickL').checked = !!r.config.arms.armleft.skip_pick;
  flUprightRender(r.config);
  document.getElementById('flEnR1').checked = ra.align.enabled !== false;
  document.getElementById('flEnR2').checked = ra.align2.enabled !== false;
  document.getElementById('flLMkType').value = la.marker.type;
  document.getElementById('flLMkId').value = la.marker.id ?? 0;
  document.getElementById('flLMkData').value = la.marker.data ?? '';
  document.getElementById('flLMkSize').value = la.marker_size_mm;
  document.getElementById('flRMk1Type').value = ra.align.marker.type;
  document.getElementById('flRMk1Id').value = ra.align.marker.id ?? 0;
  document.getElementById('flRMk1Data').value = ra.align.marker.data ?? '';
  document.getElementById('flRMk1Size').value = ra.align.marker_size_mm;
  document.getElementById('flRMk2Type').value = ra.align2.marker.type;
  document.getElementById('flRMk2Id').value = ra.align2.marker.id ?? 0;
  document.getElementById('flRMk2Data').value = ra.align2.marker.data ?? '';
  document.getElementById('flRMk2Size').value = ra.align2.marker_size_mm;
  flRenderGrips(r);
  flCutterRender(r.config);
  flBinsRender(r.config);
  flPBVSLayout(r.config);
  const cutter = r.config.cutter && r.config.cutter.enabled;
  flRefLine('flRefInfoL', [[cutter ? '裁剪放料区' : '中间件', la.ref]]);
  flRefLine('flRefInfoR', cutter
    ? [['裁剪取料位', ra.align.ref]]
    : [['中间件', ra.align.ref], ['料仓', ra.align2.ref]]);
  const obsR = ra.align.obs_pose;
  const oi = document.getElementById('flObsInfoR');
  if (oi) oi.textContent = (obsR && obsR.joints_deg)
    ? `观察位:已记录(${obsR.note || ''} ${obsR.created || ''})—— 启动PBVS 先回这里测一次拿 Δ`
    : '观察位:未记录(回退:就位 B2 点1 兼作观察位)';
  const snapL = la.ref && la.ref.snapshot;
  const imL = document.getElementById('flRefSnapL');
  imL.style.display = snapL ? '' : 'none';
  if (snapL) imL.src = snapL;
  const snapR = (ra.align2.ref && ra.align2.ref.snapshot) ||
                (ra.align.ref && ra.align.ref.snapshot);
  const imR = document.getElementById('flRefSnapR');
  imR.style.display = snapR ? '' : 'none';
  if (snapR) imR.src = snapR;
  flDbgRender();
  flRenderActions('armleft', 'flActsLeft', r);
  flRenderActions('armright', 'flActsRight', r);
}

// 双仓投放面板: 渲染 + 保存(仅右臂 B3/B4/B5 分仓示教)
function flBinsRender(cfg) {
  const b = (cfg && cfg.arms && cfg.arms.armright.bins) || {};
  const en = document.getElementById('flBinsEn');
  const per = document.getElementById('flBinsPer');
  const only = document.getElementById('flBinsOnly');
  if (!en || !per) return;
  en.checked = !!b.enabled;
  per.value = b.rounds_per ?? 2;
  if (only) only.value = b.only || 'auto';
}
document.getElementById('flBinsSave').addEventListener('click', async () => {
  try {
    await API.flConfigSet({ armright: { bins: {
      enabled: document.getElementById('flBinsEn').checked,
      rounds_per: +document.getElementById('flBinsPer').value || 2,
      only: (document.getElementById('flBinsOnly') || {}).value || 'auto' } } });
    toast('双仓投放配置已存(对下次启动生效)', 'success');
    flRefresh();
  } catch (e) { toast(e.message, 'error'); }
});

// PBVS 参考卡布局随流程形态切换: 流水线3(裁剪)每臂只有一处,R2 料仓站隐藏
function flPBVSLayout(cfg) {
  const cutter = cfg && cfg.cutter && cfg.cutter.enabled;
  const wrap = document.getElementById('flPBVSR2Wrap');
  if (wrap) wrap.style.display = cutter ? 'none' : '';
  // 两张臂卡头部的"执行顺序"说明二选一: 经典文字原样,流水线3 换裁剪版
  // (经典版写着 A1 → PBVS对准 → A2;流水线3 的 PBVS 已挪到启动处)
  for (const [cutId, clsId] of [['flOrderLCut', 'flOrderL'],
                                ['flOrderRCut', 'flOrderR']]) {
    const c = document.getElementById(cutId), n = document.getElementById(clsId);
    if (c) c.style.display = cutter ? '' : 'none';
    if (n) n.style.display = cutter ? 'none' : '';
  }
  const lt = document.getElementById('flPBVSLTitle');
  if (lt) lt.textContent = cutter
    ? '🦾 左臂 PBVS · 裁剪放料区(观察位 = A2 点2 · 启动时测一次,Δ 应用于本轮全部动作/轮次)'
    : '🦾 左臂 PBVS · 中间件(观察位 = A1 末点)';
  const rt = document.getElementById('flPBVSR1Title');
  // 裁剪方案右臂的启动顺序看有没有独立观察位(flow.py _loop_right):
  //   记了 → 启动第一步 = 回观察位做启动PBVS,定标后才就位 B2 点1 等 FILLED;
  //   没记 → 回退旧路: 先就位 B2 点1(兼作观察位),到位再测。
  // 旧文案恒写"观察位 = B2 点1",记了独立观察位时与实际顺序相反(曾致误判)。
  const rObs = cutter && cfg.arms && cfg.arms.armright &&
               cfg.arms.armright.align && cfg.arms.armright.align.obs_pose;
  if (rt) rt.textContent = !cutter
    ? '🦿 右臂 PBVS · 中间件(观察位 = B1 末点)'
    : (rObs && rObs.joints_deg
      ? '🦿 右臂 PBVS · 裁剪取料位(观察位 = 独立记录位 · 启动第一步先回观察位测一次拿 Δ,定标后才就位 B2 点1 等 FILLED)'
      : '🦿 右臂 PBVS · 裁剪取料位(观察位 = B2 点1 · 启动先就位 B2 点1,到位测一次拿 Δ 再等 FILLED)');
}

function flRefLine(id, items) {
  document.getElementById(id).textContent = items.map(([w, ref]) => {
    if (!ref) return `${w}参考:未记录`;
    const p = (ref.p_base || []).map(v => (v * 1000).toFixed(0)).join(',');
    return `${w}参考: ${ref.key || '?'} [${p}]mm z_cam=${ref.z_cam_mm}mm (${ref.created})`;
  }).join('  |  ');
}

// 从 UI 读一组码配置: ArUco → {type,id}; QR → {type,data}(留空=任意一张)
function flMarker(typeId, idId, dataId) {
  const t = document.getElementById(typeId).value;
  return t === 'qr'
    ? { type: 'qr', data: document.getElementById(dataId).value.trim() }
    : { type: 'aruco', id: +document.getElementById(idId).value };
}

// ---- 双仓示教(右臂 B3/B4/B5): 共享段 + ⬅左仓/➡右仓 两列 ----
// ---- 点位调试(2026-12-22)落在路点行上的部分: 「到这」按钮 + 含启动 Δ 的实跑位置 ----
// 会话就绪才出;没进调试 / 网页服务还没重启到新版(配置载荷里没有 debug 块)什么都不加。
function flDbgSess(arm) {
  return (typeof flCfg !== 'undefined' && flCfg && flCfg.debug &&
          flCfg.debug.sessions && flCfg.debug.sessions[arm]) || null;
}
function flDbgExpected(arm) {
  return !!(typeof flCfg !== 'undefined' && flCfg && flCfg.debug &&
            flCfg.debug.expected && flCfg.debug.expected[arm]);
}
function flDbgBits(arm, name, bin, low, i) {
  const ss = flDbgSess(arm);
  if (!ss || ss.state !== 'ready') return '';
  const p = (ss.run || {})[`${name}|${bin}|${low ? 1 : 0}|${i}`];
  // 按钮排在「实跑」文字前面: 窄列里换行时, 按钮跟着其它按钮留在第一行, 掉下去的只是文字
  return `<button data-op="dbggo" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${low ? 1 : 0}"` +
    ` title="点位调试「到这」: 走到这个点流水线实跑的位置并停住(臂在上一点就只走这一段,否则从点1顺走;不触发真空、不做到点等待)">到这</button>` +
    (p ? `<span class="muted"> → 实跑 [${p.join(', ')}]mm</span>` : '');
}
// 覆盖确认框的后缀: 调试中=会自动扣 Δ;本臂启动会做 PBVS 却没进调试=提醒别把 Δ 烤进点位
function flDbgNote(arm) {
  const ss = flDbgSess(arm);
  if (ss && ss.state === 'ready') {
    return ss.delta_mm != null
      ? '\n(点位调试中: 当前位姿会自动扣掉启动 Δ 再存 —— 下次定标后臂回到现在的位置)'
      : '\n(点位调试中: 本次不带 Δ, 按当前位姿原样记录)';
  }
  return flDbgExpected(arm)
    ? '\n注意: 本臂启动流水线时会做 PBVS 平移。臂如果现在是流水线/试跑跑过停下的位置,直接覆盖会把 Δ 烤进点位 —— 要按实跑位置调点,请先用臂卡顶部的「开始调试·带 PBVS」。'
    : '';
}
// 单个路点行: label=显示编号 / [lo,hi)=本段内允许移动的索引区间(hi=null 到末尾)
function flWpLine(arm, name, w, label, i, bin, lo, hi, low) {
  const isLow = !!low;   // 分层放料: true=『第 1 次(低位)』列 / false=原点位(高位)
  const p = (w.end_pose && w.end_pose.position) || [0, 0, 0];
  const line = document.createElement('div');
  line.className = 'row';
  line.style.cssText = 'align-items:center;gap:4px;flex-wrap:wrap;';
  line.innerHTML =
    `<span class="muted" style="min-width:36px;">点${label}</span>` +
    `<span class="badge ${w.center ? 'on' : 'off'}" data-op="wpc" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${isLow ? 1 : 0}"` +
    ` title="标记此点在双臂中心区(中间件上方重叠区)内: 回放走向它前抢中心锁,走到其后第一个非标记点(退出段走完)才交锁;都不标=整段互斥"` +
    ` style="cursor:pointer;">${w.center ? '●中点' : '○中点'}</span>` +
    `<span class="badge ${w.wait_s ? 'on' : 'off'}" data-op="wpw" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${isLow ? 1 : 0}" data-wait="${w.wait_s || ''}"` +
    ` title="到点等待: 回放走到此点(到位验证之后)停留 N 秒再走剩余段 —— 真空触发点同点配了等待时顺序=到点→等→触发真空;点我输入秒数,0=取消"` +
    ` style="cursor:pointer;">${w.wait_s ? '⏱' + w.wait_s + 's' : '⏱等'}</span>` +
    `<span class="muted" style="min-width:180px;">[${p.map(v => Math.round(v * 1000)).join(', ')}]mm</span>` +
    `<span class="muted" style="flex:1;min-width:120px;">${(w.created || '').slice(5)}${w.updated ? ' ↩' + w.updated.slice(5) : ''}</span>` +
    `<button data-op="wpow" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${isLow ? 1 : 0}" title="移臂到此点要改的姿态后点我,用当前位姿覆盖点${label}">↩覆盖</button>` +
    `<button data-op="wpdel" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${isLow ? 1 : 0}" title="删除点${label}">✕删</button>` +
    `<button data-op="wpmv" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${isLow ? 1 : 0}" data-offset="-1"${(i <= lo) ? ' disabled' : ''} title="点${label} 前移一位">↑</button>` +
    `<button data-op="wpmv" data-arm="${arm}" data-act="${name}" data-index="${i}" data-bin="${bin}" data-low="${isLow ? 1 : 0}" data-offset="1"${(hi !== null && i >= hi - 1) ? ' disabled' : ''} title="点${label} 后移一位">↓</button>`;
  line.dataset.wp = `${name}|${bin}|${isLow ? 1 : 0}|${i}`;   // 点位调试: 臂停在这个点上时高亮
  const dbg = flDbgBits(arm, name, bin, isLow, i);
  if (dbg) line.innerHTML += dbg;
  return line;
}

// 仓列面板: wps=本列点 / idx0=本列首点在数组内的真实下标(左仓尾段=split)
function flBinPane(arm, name, title, color, wps, bin, labelOff, idx0, note, low) {
  const isLow = !!low;   // 分层放料: true=『第 1 次(低位)』列 / false=原点位(高位)
  const pane = document.createElement('div');
  pane.style.cssText =
    `flex:1;min-width:260px;border:1px dashed ${color};border-radius:6px;` +
    'padding:4px 8px;font-size:13px;';
  const bar = document.createElement('div');
  bar.className = 'row';
  bar.style.cssText = 'align-items:center;gap:4px;flex-wrap:wrap;';
  bar.innerHTML =
    `<b style="color:${color};">${title}</b>` +
    `<span class="badge ${wps.length ? 'on' : 'off'}">${wps.length}点</span>` +
    `<button class="primary" data-op="add" data-arm="${arm}" data-act="${name}" data-bin="${bin}" data-low="${isLow ? 1 : 0}">📌加点</button>` +
    `<button data-op="del" data-arm="${arm}" data-act="${name}" data-bin="${bin}" data-low="${isLow ? 1 : 0}">🗑删末点</button>` +
    `<button data-op="clear" data-arm="${arm}" data-act="${name}" data-bin="${bin}" data-low="${isLow ? 1 : 0}">🧹清空</button>` +
    `<button data-op="play" data-arm="${arm}" data-act="${name}" data-bin="${bin}" data-low="${isLow ? 1 : 0}" title="试跑${title}${isLow ? '(只走这一列的低位路点)' : '整条路线(共享段+本列尾段)'}">▶试跑</button>`;
  pane.appendChild(bar);
  if (wps.length) {
    const sub = document.createElement('div');
    sub.style.cssText = 'display:flex;flex-direction:column;gap:2px;';
    wps.forEach((w, i) => sub.appendChild(
      flWpLine(arm, name, w, labelOff + i + 1, idx0 + i, bin,
               idx0, idx0 + wps.length, isLow)));
    pane.appendChild(sub);
  } else {
    const e = document.createElement('div');
    e.className = 'muted';
    e.style.cssText = 'margin:2px 0;';
    e.textContent = note;
    pane.appendChild(e);
  }
  return pane;
}

// 双仓动作整块: 标题行(真空/说明) + 共享段(可调 split) + 左右两仓列
function flBinActionRow(arm, name, a, cfg) {
  const wps = a.waypoints || [];
  const b = a.bins || {};
  const split = Math.max(0, Math.min(b.split || 0, wps.length));
  const tail = b.tail || [];
  const vac = a.vacuum;
  const box = document.createElement('div');
  box.style.cssText = 'border:1px solid #345;border-radius:6px;padding:6px 8px;margin:6px 0;';
  const head = document.createElement('div');
  head.className = 'row';
  head.style.cssText = 'align-items:center;flex-wrap:wrap;gap:6px;';
  head.innerHTML =
    `<b style="min-width:64px;">${name.split('_')[0]}</b>` +
    `<input data-op="title" data-arm="${arm}" data-act="${name}" value="${(a.title || '').replace(/"/g, '&quot;')}"` +
    ` title="步骤说明,可直接修改(回车或点别处保存)"` +
    ` style="flex:1;min-width:200px;color:#8aa7b0;background:transparent;border:1px dashed #456;border-radius:4px;padding:2px 6px;" />` +
    `<span class="badge ${wps.length ? 'on' : 'off'}">⬅${wps.length}</span>` +
    `<span class="badge ${tail.length ? 'on' : 'off'}">➡${tail.length}</span>` +
    `<label title="直线到达: 各路点按示教位姿走笛卡尔直线(与吸取下探同一种走法),不走关节插值 —— 适合下降/放置这类短距离段;长距离转移段别开(关节回放更快更稳)(规划/到位失败会停线)"><input type="checkbox" data-op="lin" data-arm="${arm}" data-act="${name}"${a.linear ? ' checked' : ''} /> 直线</label>` +
    `<label>真空
       <select data-op="vev" data-arm="${arm}" data-act="${name}">
         <option value="none"${!vac ? ' selected' : ''}>无</option>
         <option value="grab"${vac && vac.event === 'grab' ? ' selected' : ''}>吸取</option>
         <option value="release"${vac && vac.event === 'release' ? ' selected' : ''}>释放</option>
       </select></label>` +
    `<label>@
       <select data-op="vat" data-arm="${arm}" data-act="${name}">
         <option value="end"${!vac || vac.at === 'end' ? ' selected' : ''}>终点后</option>
         <option value="start"${vac && vac.at === 'start' ? ' selected' : ''}>起点前</option>
         <option value="k"${vac && !['start','end'].includes(String(vac.at)) ? ' selected' : ''}>第k点后</option>
       </select></label>` +
    `<label>k <input type="number" min="0" step="1" size="2" value="${vac && !['start','end'].includes(String(vac.at)) ? vac.at : 0}"
              data-op="vk" data-arm="${arm}" data-act="${name}"></label>`;
  box.appendChild(head);
  // 共享段(前 split 点两仓共用,B3 默认 2:点3=料仓上方起分仓)
  const sh = document.createElement('div');
  sh.style.cssText = 'margin:4px 0 2px 0;';
  const shBar = document.createElement('div');
  shBar.className = 'row';
  shBar.style.cssText = 'align-items:center;gap:4px;flex-wrap:wrap;';
  shBar.innerHTML =
    `<span style="color:#6dd49a;">🔗 共享段(两仓同走)</span>` +
    `<label title="waypoints 前 N 点两仓共用,其后=左仓尾段;B3 录 3 点时 N=2 即点3(料仓上方)起分仓">前
       <input type="number" min="0" max="${wps.length}" step="1" value="${split}" size="2"
              data-op="split" data-arm="${arm}" data-act="${name}" /> 点共用</label>` +
    `<span class="muted">删共享段点会自动跟着缩</span>`;
  sh.appendChild(shBar);
  if (split > 0) {
    const sub = document.createElement('div');
    sub.style.cssText = 'margin-left:24px;display:flex;flex-direction:column;gap:2px;';
    wps.slice(0, split).forEach((w, i) => sub.appendChild(
      flWpLine(arm, name, w, i + 1, i, 'L', 0, split)));
    sh.appendChild(sub);
  }
  // B4 分层放料: 子块(按仓开关 + 每仓一列『第 1 次(低位)』)排在原点位两列之前
  if (name === 'B4_place') box.appendChild(flTwoLevelBlock(arm, name, a, cfg));
  box.appendChild(sh);
  // 左右两仓列(并排)
  const cols = document.createElement('div');
  cols.style.cssText = 'display:flex;gap:8px;flex-wrap:wrap;margin-top:2px;';
  // B4 分层放料: 下面两列 = 高位(原点位,默认);『第 1 次(低位)』两列在上方子块里
  const t1 = name === 'B4_place' ? ' · 高位(默认)' : '';
  cols.appendChild(flBinPane(arm, name, `⬅ 左仓(料仓1)${t1}`, '#6da8d4',
                             wps.slice(split), 'L', split, split,
                             '左仓尾段为空:运行到共享段末点即停(补录放置/退出点)'));
  cols.appendChild(flBinPane(arm, name, `➡ 右仓(料仓2)${t1}`, '#d49a6d',
                             tail, 'R', split, 0,
                             '空=两仓走同一路线(左仓整条)—— 在右臂摆到右仓位后点『📌加点』补录'));
  box.appendChild(cols);
  return box;
}

// B4 分层放料子块(2026-12-10,仅 B4_place;排在原点位两列之前): 每仓"第 1 次走低位"的
// 开关 + 『第 1 次(低位)』两列。**原点位 = 高位**(下面那两列;第 2 次起走它,也是
// 没勾时的默认行为);勾上的仓第 1 次投放改走这里的低位点(第 3 次起沿用高位)。
// 后端不支持(配置里没有 bins.two_level / B4.bins.low = 网页服务还没重启到新版)时
// 只给一行提示、不出任何控件 —— 旧后端会忽略 low 字段,把"低位点"静默记进原点位列。
function flTwoLevelBlock(arm, name, a, cfg) {
  const box = document.createElement('div');
  box.style.cssText = 'margin:4px 0 6px;border:1px dashed #c9a0dc;border-radius:6px;padding:4px 8px;font-size:13px;';
  const bins = ((cfg.arms || {}).armright || {}).bins || {};
  const tl = bins.two_level, low = (a.bins || {}).low;
  if (!tl || !low) {
    box.appendChild(flNote('📶 分层放料(每次到仓的第 1 轮走低位点,其余轮走高位的原点位;左右仓分别启停): 网页服务重启到新版后才可配置'));
    return box;
  }
  const C = '#c9a0dc';
  const tip = b => `勾上: 每次到${b === 'L' ? '⬅左仓' : '➡右仓'}的第 1 轮走下面『` +
    (b === 'L' ? '⬇ 左仓' : '⬇ 右仓') + '·第 1 次(低位)』列的点,其余轮走高位的原点位' +
    `(每 ${+bins.rounds_per || 2} 轮到一次仓;两次到仓之间把料取走)`;
  const bar = document.createElement('div');
  bar.className = 'row';
  bar.style.cssText = 'align-items:center;flex-wrap:wrap;gap:8px;';
  bar.innerHTML =
    `<b style="color:${C};">📶 分层放料</b>` +
    `<label title="${tip('L')}"><input type="checkbox" data-op="twolevel" data-bin="L"${tl.L ? ' checked' : ''} /> ⬅ 左仓</label>` +
    `<label title="${tip('R')}"><input type="checkbox" data-op="twolevel" data-bin="R"${tl.R ? ' checked' : ''} /> ➡ 右仓</label>` +
    '<span class="muted">勾上的仓: 每次到仓的第 1 轮走下面『第 1 次(低位)』列的点,其余轮走高位的原点位;' +
    '勾选即保存,对下次启动生效</span>';
  box.appendChild(bar);
  const cols = document.createElement('div');
  cols.style.cssText = 'display:flex;gap:8px;flex-wrap:wrap;margin-top:2px;';
  cols.appendChild(flBinPane(arm, name, '⬇ 左仓·第 1 次(低位)', C, low.L || [], 'L', 0, 0,
                             '未示教: 把臂摆到左仓第 1 次的放料位后点『📌加点』(左仓没勾分层放料时用不到)', true));
  cols.appendChild(flBinPane(arm, name, '⬇ 右仓·第 1 次(低位)', C, low.R || [], 'R', 0, 0,
                             '未示教: 把臂摆到右仓第 1 次的放料位后点『📌加点』(右仓没勾分层放料时用不到)', true));
  box.appendChild(cols);
  return box;
}

// ---- 动作列表里的自动步骤标注(只显示,不参与任何控制) ---------------------
// 两类元素,都插在动作卡之间,位置照抄 flow.py 的实际执行序:
//   ⇣ 绿色分隔行  = PBVS 对准闸门(flGateSeps)
//   虚线框 / 灰字行 = 其余自动步骤(视觉吸取、等推杆、断真空、置令牌、夹爪整形…)
// 全部按**已保存**的方案配置现算: 开关一变(跳过视觉吸取 / 沿用右臂启动误差 /
// 校准期间左臂不动 / 夹爪插槽 / 双仓…),标注跟着变。块里没有任何按钮/控件,
// 点击会被 flHandleAction 忽略(它只认 data-op)。
function flCutterOn(cfg) {
  return !!(cfg && cfg.cutter && cfg.cutter.enabled);
}

// ⇣ 分隔行: 返回 {动作名: 文字},渲染在该动作卡之后,与 flow.py 的闸门调用点
// 一一对应:
//   经典流程(流水线1/2): A1 后测中间件站、B1 后测中间件站、B3 后测料仓站
//     (_loop_left / _loop_right 的 _gate_or_skip)
//   流水线3(裁剪): 过程闸门不存在,每臂只剩一处 ——
//     左臂 = 每次到 A2 等待点(等完推杆)走放料区闸门(_loop_left_cutter);
//     右臂 = 启动PBVS(_startup_pbvs),排在 B0 之后、B1 之前;verify/off 不测。
// off(T0 纯回放)/该站停用/观察位动作没有路点 = 运行时不会测,这里就不显示。
function flGateSeps(cfg, arm) {
  const out = {};
  const a = (cfg.arms || {})[arm] || {};
  const acts = a.actions || {};
  const g = cfg.gate || {};
  const mode = g.mode || 'verify';
  if (mode === 'off') return out;
  const on = slot => !!slot && slot.enabled !== false;
  const hasPts = name => !!(((acts[name] || {}).waypoints) || []).length;
  if (flCutterOn(cfg)) {
    if (arm === 'armleft') {
      if (on(a.align) && hasPts('A2_place')) {
        out.A2_place = mode !== 'startup'
          ? '⇣ PBVS 对准 · 裁剪放料区(自动 · 每次到 A2 等待点都测,对准后才放料) ⇣'
          : g.share_startup
            ? '⇣ 启动 PBVS · 裁剪放料区(已勾『左臂沿用右臂启动误差』: 右臂定标成功则这里不测,没定标才在 A2 等待点测一次) ⇣'
            : '⇣ 启动 PBVS · 裁剪放料区(自动 · 仅首轮: 到 A2 等待点等完推杆后测一次,Δ 应用于左臂全程,此后不再测) ⇣';
      }
    } else if (mode === 'startup' && on(a.align) && a.align.ref
               && hasPts('B2_pick')) {
      out.B0_pre = ((a.align.obs_pose || {}).joints_deg)
        ? '⇣ 启动 PBVS · 裁剪取料位(自动 · 仅首轮: 先回观察位测一次,Δ 应用于右臂全程,此后不再测) ⇣'
        : '⇣ 启动 PBVS · 裁剪取料位(自动 · 仅首轮: 就位 B2 点1 后测一次,Δ 应用于右臂全程,此后不再测) ⇣';
    }
    return out;
  }
  const stations = arm === 'armleft'
    ? [['A1_transfer', a.align, '中间件']]
    : [['B1_approach', a.align, '中间件'], ['B3_transfer', a.align2, '料仓']];
  const live = stations.filter(([act, slot]) => on(slot) && hasPts(act));
  if (mode === 'startup') {
    // 启动测一次: 只有第一个启用站真测,之后的站与轮次全跳过(_gate_or_skip)
    const first = live[0];
    if (first) out[first[0]] =
      `⇣ ${first[2]}站 · 启动 PBVS(自动 · 仅首轮在这里测一次,Δ 应用于该臂全程,之后的站与轮次都不再测) ⇣`;
  } else {
    for (const [act, slot, name] of live)
      out[act] = `⇣ PBVS 对准 · ${name}(自动,对准后才播下一个动作) ⇣`;
  }
  return out;
}

function flGateSep(text) {
  const sep = document.createElement('div');
  sep.style.cssText = 'text-align:center;padding:1px 0;font-size:12px;color:#6dd49a;';
  sep.textContent = text;
  return sep;
}

// 虚线框: 标题一行 + lines(每行 = [标签, 说明, 是否仅首轮])
function flAutoBox(color, title, lines) {
  const box = document.createElement('div');
  box.style.cssText =
    `border:1px dashed ${color};border-radius:6px;padding:5px 10px;` +
    `margin:2px 0 6px 34px;font-size:13px;line-height:1.75;color:${color};`;
  box.innerHTML =
    `<div>${title}</div>` +
    lines.map(([tag, text, once]) =>
      `<div style="padding-left:1.2em;"><b>${tag}</b>` +
      (once ? '<span style="border:1px solid currentColor;border-radius:4px;' +
              'padding:0 5px;font-size:11px;margin-left:6px;opacity:.85;">仅首轮</span>' : '') +
      ` <span class="muted">— ${text}</span></div>`).join('');
  return box;
}

// 灰字单行提示
function flNote(text) {
  const d = document.createElement('div');
  d.className = 'muted';
  d.style.cssText = 'margin:0 0 6px 34px;';
  d.textContent = text;
  return d;
}

// 夹爪整形插槽(『动作间夹爪整形』卡)的回显: 没启用返回 null
function flGripText(r, arm, slot) {
  const g = ((r.config.arms[arm] || {}).post_grippers || {})[slot];
  if (!g || !g.enabled) return null;
  const where = (((r.post_grip_slots || {})[arm] || {})[slot] || slot);
  return `夹爪开口→${g.position},等 ${g.wait_s}s(『动作间夹爪整形』卡的 ${where} 插槽)`;
}
function flGripLine(r, arm, slot) {
  const t = flGripText(r, arm, slot);
  return t ? flNote('🤏 夹爪整形(自动): ' + t) : null;
}

// ---- 流水线3(裁剪)各隐藏步骤的内容(顺序 = flow.py 实际执行序) ----
// 校准期间左臂限速并行(gate.left_cal_speed_pct,2026-12-15)是否生效 —— 与后端
// FlowRunner.cal_source 同判: 『启动测一次』+『校准期间左臂不动』未勾 + 填了限速%
// + 右臂启动时真会做 PBVS(启用·有参考·B2 有路点)。生效时左臂不再在轮首干等,
// 沿用右臂启动误差挪到吸完第①摞之后(见 flAdoptBox)。
function flCalPar(cfg) {
  const g = (cfg && cfg.gate) || {};
  const a = ((cfg && cfg.arms) || {}).armright || {};
  const al = a.align || {};
  const rCal = (g.mode || 'verify') === 'startup' && al.enabled !== false && !!al.ref
    && !!((((a.actions || {}).B2_pick || {}).waypoints) || []).length;
  return rCal && !g.left_wait_cal && +g.left_cal_speed_pct > 0;
}

// 左臂 · A1 之后(视觉吸取之后): 沿用右臂启动误差 —— 只在『校准期间左臂限速并行』
// 下显示(否则它仍在列表顶部的轮首框里)
function flAdoptBox(r) {
  const g = r.config.gate || {};
  if (!g.share_startup || !flCalPar(r.config)) return null;
  return flAutoBox('#6da8d4',
    '\u{1F9ED} 沿用右臂启动误差(自动 · 仅首轮,吸完第①摞、去 A2 放料之前)', [
    ['等右臂定标', '勾了『左臂沿用右臂启动误差』: 这里才等右臂启动 PBVS 定标(通常早已收尾,零等待),把同一 Δ 换算到左臂基座系后应用到左臂全部路点;右臂没定标时左臂改用自己的 PBVS 配置'],
    ['吸不到时', '第①摞在校准前吸不到(没检到袋/直线规划不出): 先沿用 Δ,再回校准好的 A1 重吸一次'],
  ]);
}

// 左臂 · 列表顶部: 轮首(_loop_left_cutter 循环体开头)
function flRoundStartBox(r) {
  const cfg = r.config, g = cfg.gate || {};
  const startup = (g.mode || 'verify') === 'startup';
  const lines = [];
  const par = !!flCalPar(cfg);          // 校准期间左臂限速并行(与后端生效条件同判)
  const pct = +g.left_cal_speed_pct || 0;
  if (startup && g.left_wait_cal)
    lines.push(['⏳ 等右臂校准完',
      '勾了『校准期间左臂不动』: 先等右臂启动 PBVS 校准收尾,左臂和升降台才开始动作', true]);
  const gs = flGripText(r, 'armleft', 'start');
  if (gs) lines.push(['🤏 夹爪整形(循环首)', gs]);
  lines.push(['⬆ 升降回零',
    '升降台先升到最高(撞上限位),保证后面"从最高点降 N 圈 = 中间点"的基准;启动前预检已确认在最高点时免动', true]);
  lines.push(['🔁 升降到中间点(后台)',
    `与吸第①摞并行: 等上一轮推②完成 → 等右臂取走(EMPTY)→${par ? '(首轮先等右臂启动 PBVS 校准收尾)→ ' : ''}升降台从最高点降 ${+(cfg.cutter || {}).middle_revs || 11} 圈到中间点(第①摞接料高度);▶ 左臂测试不等 EMPTY`]);
  if (startup && g.share_startup && !par)
    lines.push(['🧭 沿用右臂启动误差',
      '勾了『左臂沿用右臂启动误差』: 等右臂启动 PBVS 定标完,把同一 Δ 换算到左臂基座系后应用到左臂全部路点;右臂没定标时左臂改用自己的 PBVS 配置', true]);
  if (par) {
    lines.push(['\u{1F422} 校准期间左臂限速 ' + pct + '%',
      '右臂启动 PBVS 校准收尾前,左臂照常回 A1/扫描/吸取,各段速度不超过该值(与顶栏全局速度取小);校准一收尾,下一段起恢复原速', true]);
    if (!g.share_startup)
      lines.push(['\u{26A0} A2 按示教位放',
        '没勾『左臂沿用右臂启动误差』: A2 按示教位放、不应用右臂定标的 Δ,去 A2 前也不等校准(示教位就是当前的放料位时保持这样;整机挪动后示教位失效才勾它)', true]);
  }
  return flAutoBox('#6da8d4', '🔁 轮首(自动 · 每轮一遍,标"仅首轮"的只跑第一次)', lines);
}

// ---- 颠倒袋转正(arms.armleft.upright_fix,2026-12-07;左臂卡顶部的复选框) ----
// 开关回填 + 灰字现算: 按已保存的 A2 示教,转正时点2 的 J7 会变成多少
// (J7 轴=吸嘴轴: 只改这一个关节,吸嘴位置不动)。限位由后端启动自检把关,这里只显示数值。
function flUprightRender(cfg) {
  const el = document.getElementById('flUprightL');
  if (!el) return;
  const L = (cfg && cfg.arms && cfg.arms.armleft) || {};
  const u = L.upright_fix || {};
  el.checked = !!u.enabled;
  const fix = +u.j7_deg || -180;
  const fixTxt = (fix > 0 ? '+' : '') + fix.toFixed(0);
  const wps = (((L.actions || {}).A2_place || {}).waypoints) || [];
  const info = document.getElementById('flUprightInfo');
  if (!info) return;
  // 非裁剪方案: 经典流程的 A2 走笛卡尔重锚,带不了 180° 腕部自转 —— 勾了也不转(后端同判)
  const head = !flCutterOn(cfg)
    ? (u.enabled
      ? '本方案未启用裁剪编排 —— 转正不生效(只在流水线3 这类裁剪方案里转)。'
      : '转正只在裁剪方案(流水线3)生效;本方案未启用裁剪编排。')
    : '';
  let tail;
  if (wps.length < 2) {
    tail = `A2 现 ${wps.length} 个路点: 转 J7 发生在点1→点2 这一段,没有点2 就无处可转`;
  } else {
    const j7 = wps.map(w => (w.joints_deg || [])[6]);
    tail = (typeof j7[0] !== 'number' || typeof j7[1] !== 'number')
      ? 'A2 路点里读不到 J7(关节角不是 7 个?)—— 转正前请重新示教 A2'
      : `按当前 A2 示教: 点1 J7 ${j7[0].toFixed(1)}° → 点2 J7 ${j7[1].toFixed(1)}°` +
        `;转正的袋在点1→点2 这一段里转 ${fixTxt}°,点2 变 ${(j7[1] + fix).toFixed(1)}°` +
        (wps.length > 2 ? `(点3 起同为 ${fixTxt}°)` : '') +
        ';放完回 A1 的关节回放把 J7 转回示教值';
  }
  info.textContent = head + tail;
}

// 左臂 · A2 动作本身(不是独立步骤): 颠倒袋转正的标注 —— 勾了才显示,按已保存配置现算
function flUprightNote(r) {
  const L = (r.config.arms || {}).armleft || {};
  const u = L.upright_fix || {};
  if (!u.enabled) return null;
  if (!flCutterOn(r.config))
    return flNote('🔁 颠倒袋转正: 已勾选,但本方案未启用裁剪编排 —— 不生效(只在流水线3 这类裁剪方案里转;经典流程的 A2 是笛卡尔重锚,带不了 180° 腕部自转)');
  if (L.skip_pick)
    return flNote('🔁 颠倒袋转正: 已勾选,但『跳过视觉吸取』也勾着 —— 不检测就判不出颠倒,不会转');
  const n = ((((L.actions || {}).A2_place || {}).waypoints) || []).length;
  if (n < 2)
    return flNote(`🔁 颠倒袋转正: 已勾选,但 A2 只有 ${n} 个路点(转 J7 发生在点1→点2 这一段)—— 不会转`);
  const fix = +u.j7_deg || -180;
  const fixTxt = (fix > 0 ? '+' : '') + fix.toFixed(0);
  return flNote('🔁 颠倒袋转正(自动 · 只对扫描时判出『袋头朝下』的袋生效): A2 点1→点2 这一段里只转 J7 ' +
    `${fixTxt}°(吸嘴位置不动,其余关节照示教走,不加点不单独停顿);放完回 A1 的路上 J7 自动转回`);
}

// 左臂 · A1 之后: 视觉吸取(_pick_or_skip —— 夹在 A1 与 A2 之间,每轮 2 次)
function flPickBox(r) {
  if (r.config.arms.armleft.skip_pick) {
    return flAutoBox('#8aa7b0', '👁 视觉吸取 —— 已跳过(左臂 PBVS 卡勾了『跳过视觉吸取』)', [
      ['A1 到位后', '不检测、不动臂、不吸真空,直接去 A2'],
      ['放料', 'A2 处只发断真空指令,令牌/推杆/升降时序不变'],
    ]);
  }
  return flAutoBox('#6dd49a', '👁 视觉吸取(自动 · 无需示教,参数沿用『物料检测』页)',
                   FL_PICK_STEPS_CUT);
}

// 左臂 · A2 之后 ①: 在 A2 等待点(末点)等推杆让位
function flWaitPushBox(r) {
  return flAutoBox('#6da8d4', '⏳ 等推杆让位(自动 · 到 A2 等待点之后,每轮 2 次)', [
    ['第①摞', '等上一轮推②回位(托盘让出来)才放;通常吸料途中已完成,到点即过。首轮没有上一轮,不等'],
    ['第②摞', '等推①发出并回位(回位 = 升降已在最低)才放;到点时已回则直接放'],
  ]);
}

// 左臂 · A2 之后 ②: 断真空放料 → 后台推①/推② → 置 FILLED
function flPlaceBox(r) {
  const L = r.config.arms.armleft;
  const n = ((((L.actions || {}).A2_place || {}).waypoints) || []).length;
  const mode = (L.vacuum_release || {}).mode || 'manual';
  const how = mode === 'valve' ? '断电磁阀放料'
    : mode === 'gripper' ? '夹爪联动放料' : '进人工断真空窗口(手动模式)';
  const lines = [[
    '⚡ 断真空放料',
    n <= 2
      ? `A2 现 ${n} 点示教: 末点既是等待位也是释放位 —— 等完推杆后由流程直接${how}`
      : `A2 现 ${n} 点示教: 先只走到点2 等推杆/对准,再回放点3 起的下降·释放段(真空按本动作行的「真空」设置在段内触发;没配释放 = 推②前停线)`]];
  lines.push(
    ['↪ 推①(后台)', '第①摞放好后,等升降已在中间点 → 推去剪切第①摞,回程升降降到最低(与吸第②摞并行)'],
    ['↪ 推②(后台)', '第②摞放好后,先校验本轮已放满 2 摞(不足 = 停线,不推空仓)→ 推去剪切第②摞,回程升降升到最高'],
    ['📨 FILLED', '推②完成即置 FILLED,通知右臂来夹取;左臂不等,立刻回 A1 进下一轮']);
  return flAutoBox('#6da8d4', '🔓 断真空放料 → 推① / 推②(自动 · 推杆在后台走)', lines);
}

// 右臂 · B0 之后: 提前就位 B2 点1(B2 没路点 = 整段就位/等料都不做,返回 null)
function flReadyBox(r) {
  const b2 = ((r.config.arms.armright || {}).actions || {}).B2_pick || {};
  if (!(b2.waypoints || []).length) return null;
  return flAutoBox('#6da8d4', '🚶 提前就位(自动 · 每轮)', [
    ['就位', '先只走 B2 的点1(夹取接近位),把接近行程在等料时走掉;B2 后面的点等 FILLED 到了才走'],
  ]);
}
const FL_WAIT_FILLED =
  '⏳ 等 FILLED(自动): 左臂两摞放好、推②完成且升降到最高才开始夹取;启动首轮台面是空的,' +
  '右臂先待命属正常(▶ 右臂测试是单臂模式,不等 FILLED)';

// 右臂 · B2 / B4 之后: 夹爪整形插槽(流水线3 右臂的"夹"和"放"就靠它)
function flGripDoneBox(r, slot, title, verb, extra) {
  const t = flGripText(r, 'armright', slot)
    || `『动作间夹爪整形』卡的 ${(((r.post_grip_slots || {}).armright || {})[slot] || slot)} 插槽未启用 —— 夹爪不动作`;
  return flAutoBox('#6da8d4', title, [[verb, t], ...extra]);
}

// 右臂 · B4 之后: 分层放料标注(按已保存的配置现算;双仓没启用或两仓都没勾 = 不显示)
function flTwoLevelNote(r) {
  const rb = ((r.config.arms || {}).armright || {}).bins || {};
  const tl = rb.two_level || {};
  if (!rb.enabled || !(tl.L || tl.R)) return null;
  const how = on => on ? '每次到仓的第 1 轮走『第 1 次(低位)』列的点,其余轮走高位的原点位'
    : '未启用(每次都走高位原点位)';
  return flAutoBox('#c9a0dc', '📶 分层放料(自动 · 每次到仓从低位开始)', [
    ['⬅ 左仓', how(tl.L)], ['➡ 右仓', how(tl.R)]]);
}

// 动作卡之后插入: ⇣ 分隔行 + 自动步骤块(顺序 = 实际执行顺序)
function flAppendAfter(el, arm, name, r, seps) {
  const cfg = r.config;
  const put = node => { if (node) el.appendChild(node); };
  const sep = seps[name] ? flGateSep(seps[name]) : null;
  if (!flCutterOn(cfg)) {
    // ---- 经典流程: 保持原样,只补左臂两条令牌提示(_loop_left) ----
    if (arm === 'armleft' && name === 'A1_transfer') {
      put(sep);
      // center_serialize 关着时,左臂对准完先等右臂取走上一件才播 A2
      if (!(cfg.safety || {}).center_serialize)
        put(flNote('⏳ 等 EMPTY(自动): 右臂把上一件中间件取走后,才播 A2'));
    } else if (arm === 'armleft' && name === 'A2_place') {
      put(flUprightNote(r));                 // 颠倒袋转正(勾了才显示): 发生在 A2 点1→点2 段里
      put(flNote('📨 置 FILLED(自动): 通知右臂来取料,左臂接着进下一轮'));
    } else {
      put(sep);
    }
    if (arm === 'armright' && name === 'B4_place') put(flTwoLevelNote(r));
    return;
  }
  // ---- 流水线3(裁剪) ----
  if (arm === 'armleft') {
    if (name === 'A1_transfer') {
      put(flPickBox(r));                     // 视觉吸取夹在 A1 与 A2 之间
      put(flGripLine(r, arm, name));         // A1 插槽在吸取之后才执行
      put(flAdoptBox(r));                    // 校准期间左臂限速并行: 沿用右臂启动误差挪到这里(勾了才显示)
    } else if (name === 'A2_place') {
      put(flUprightNote(r));                 // 颠倒袋转正(勾了才显示): 发生在 A2 点1→点2 段里
      put(flWaitPushBox(r));
      put(sep);                              // 闸门夹在"等完推杆"与"断真空"之间
      put(flPlaceBox(r));
    }
    return;
  }
  if (name === 'B0_pre') {
    // 整线启动顺序(都在 B0 之后、B1 之前): 记了独立观察位 = 先回观察位测 →
    // 就位 B2 点1;没记 = 先就位 B2 点1 → 到位再测;之后都停在点1 等 FILLED
    const obsFirst = !!((((cfg.arms.armright || {}).align || {}).obs_pose || {})
                        .joints_deg);
    const ready = flReadyBox(r);
    put(flGripLine(r, arm, name));
    if (obsFirst) put(sep);
    put(ready);
    if (!obsFirst) put(sep);
    if (ready) put(flNote(FL_WAIT_FILLED));
    return;
  }
  if (!['B2_pick', 'B4_place'].includes(name)) put(flGripLine(r, arm, name));
  if (name === 'B2_pick') {
    put(flGripDoneBox(r, 'B2_pick', '🤏 夹取收尾(自动)', '✊ 闭爪', [[
      '📨 EMPTY',
      '闭爪之后才置 EMPTY(先夹紧再交令牌): 通知左臂"右臂已取走",升降台才会降到中间点接下一轮']]));
  } else if (name === 'B4_place') {
    put(flTwoLevelNote(r));                 // 分层放料(勾了才显示): 说明这一轮 B4 走哪层
    put(flGripDoneBox(r, 'B4_place', '👐 放料收尾(自动)', '✋ 松爪', []));
  }
}

// 动作列表末尾(一轮走完处)
function flAppendTail(el, arm, r) {
  const cfg = r.config;
  if (arm === 'armleft' && flCutterOn(cfg)) {
    el.appendChild(flNote('↻ 回到 A1: 本轮内 A1 → 视觉吸取 → A2 再走一遍(第②摞);两摞放好、推②发出后进下一轮'));
    const g = flGripLine(r, arm, 'A2_place');      // A2 插槽在推②发出之后才执行
    if (g) el.appendChild(g);
  }
  const bins = (cfg.arms.armright || {}).bins || {};
  if (arm === 'armright' && bins.enabled) {
    const only = bins.only || 'auto', k = +bins.rounds_per || 2;
    const how = only === 'L' ? '仓选择已锁定,只跑 ⬅ 左仓'
      : only === 'R' ? '仓选择已锁定,只跑 ➡ 右仓'
      : `每 ${k} 轮切一仓: 第 1~${k} 轮走左仓路线,第 ${k + 1}~${2 * k} 轮走右仓路线,如此交替`;
    el.appendChild(flNote(`🔀 双仓投放(自动): B3/B4/B5 按当轮的仓走各自路线 —— ${how}`));
  }
}

function flRenderActions(arm, containerId, r) {
  const el = document.getElementById(containerId);
  el.innerHTML = '';
  const cfg = r.config;
  const cutter = flCutterOn(cfg);
  const seps = flGateSeps(cfg, arm);     // ⇣ 分隔行: 哪些动作后有、写什么
  if (arm === 'armleft' && cutter) {
    // 流水线3: 视觉吸取挪到 A1 之后(见 flAppendAfter),顶部换成轮首的升降/等待
    el.appendChild(flRoundStartBox(r));
  }
  // 左臂(经典流程): 视觉吸取序列(①-⑤ 全自动)显示在 A1 之前,与 PBVS 分隔行同款风格
  if (arm === 'armleft' && !cutter) {
    const box = document.createElement('div');
    box.style.cssText =
      'border:1px dashed #6dd49a;border-radius:6px;padding:6px 10px;' +
      'margin:4px 0 8px;font-size:13px;line-height:1.8;';
    box.innerHTML =
      '<div style="color:#6dd49a;">👁 视觉吸取(自动 · 无需示教,' +
      '参数沿用『物料检测』页)</div>' +
      FL_PICK_STEPS.map(([t, d]) =>
        `<div><b>${t}</b> <span class="muted">— ${d}</span></div>`).join('') +
      '<div class="muted">↓ 吸住后进入示教动作 A1</div>';
    el.appendChild(box);
    // center_serialize 开着时,吸取后先等右臂取走上一件才进 A1(_loop_left)
    if ((cfg.safety || {}).center_serialize)
      el.appendChild(flNote('⏳ 等 EMPTY(自动): 右臂把上一件中间件取走后,才进 A1'));
  }
  const acts = cfg.arms[arm].actions;
  const binsOn = arm === 'armright'
    && !!((cfg.arms.armright || {}).bins || {}).enabled;
  for (const name of Object.keys(acts)) {
    const a = acts[name];
    if (binsOn && ['B3_transfer', 'B4_place', 'B5_extra'].includes(name)) {
      el.appendChild(flBinActionRow(arm, name, a, cfg));
      flAppendAfter(el, arm, name, r, seps);
      continue;
    }
    const vac = a.vacuum;
    const div = document.createElement('div');
    div.className = 'row';
    div.style.cssText = 'margin:4px 0;align-items:center;flex-wrap:wrap;gap:6px;';
    div.innerHTML =
      `<b style="min-width:64px;">${name.split('_')[0]}</b>` +
      `<input data-op="title" data-arm="${arm}" data-act="${name}" value="${(a.title || '').replace(/"/g, '&quot;')}"` +
      ` title="步骤说明,可直接修改(回车或点别处保存)"` +
      ` style="flex:1;min-width:220px;color:#8aa7b0;background:transparent;border:1px dashed #456;border-radius:4px;padding:2px 6px;" />` +
      `<span class="badge ${a.waypoints.length ? 'on' : 'off'}">${a.waypoints.length}点</span>` +
      `<button class="primary" data-op="add" data-arm="${arm}" data-act="${name}">📌加路点</button>` +
      `<button data-op="del" data-arm="${arm}" data-act="${name}">🗑删末点</button>` +
      `<button data-op="clear" data-arm="${arm}" data-act="${name}">🧹清空</button>` +
      `<button data-op="play" data-arm="${arm}" data-act="${name}">▶试跑</button>` +
      `<label title="直线到达: 各路点按示教位姿走笛卡尔直线(与吸取下探同一种走法),不走关节插值 —— 适合下降/放置这类短距离段;长距离转移段别开(关节回放更快更稳)(规划/到位失败会停线)"><input type="checkbox" data-op="lin" data-arm="${arm}" data-act="${name}"${a.linear ? ' checked' : ''} /> 直线</label>` +
    `<label>真空
         <select data-op="vev" data-arm="${arm}" data-act="${name}">
           <option value="none"${!vac ? ' selected' : ''}>无</option>
           <option value="grab"${vac && vac.event === 'grab' ? ' selected' : ''}>吸取</option>
           <option value="release"${vac && vac.event === 'release' ? ' selected' : ''}>释放</option>
         </select></label>` +
      `<label>@
         <select data-op="vat" data-arm="${arm}" data-act="${name}">
           <option value="end"${!vac || vac.at === 'end' ? ' selected' : ''}>终点后</option>
           <option value="start"${vac && vac.at === 'start' ? ' selected' : ''}>起点前</option>
           <option value="k"${vac && !['start','end'].includes(String(vac.at)) ? ' selected' : ''}>第k点后</option>
         </select></label>` +
      `<label>k <input type="number" min="0" step="1" size="2" value="${vac && !['start','end'].includes(String(vac.at)) ? vac.at : 0}"
               data-op="vk" data-arm="${arm}" data-act="${name}"></label>`;
    el.appendChild(div);
    // ---- 逐点编辑: 覆盖(当前位姿)/删除/前后移动 ----
    if (a.waypoints.length) {
      const sub = document.createElement('div');
      sub.style.cssText = 'margin:0 0 6px 70px;display:flex;flex-direction:column;gap:2px;';
      a.waypoints.forEach((w, i) => {
        const p = (w.end_pose && w.end_pose.position) || [0, 0, 0];
        const line = document.createElement('div');
        line.className = 'row';
        line.style.cssText = 'align-items:center;gap:4px;flex-wrap:wrap;';
        line.innerHTML =
          `<span class="muted" style="min-width:36px;">点${i + 1}</span>` +
          `<span class="badge ${w.center ? 'on' : 'off'}" data-op="wpc" data-arm="${arm}" data-act="${name}" data-index="${i}"` +
          ` title="标记此点在双臂中心区(中间件上方重叠区)内: 回放走向它前抢中心锁,走到其后第一个非标记点(退出段走完)才交锁;都不标=整段互斥"` +
          ` style="cursor:pointer;">${w.center ? '●中点' : '○中点'}</span>` +
          `<span class="badge ${w.wait_s ? 'on' : 'off'}" data-op="wpw" data-arm="${arm}" data-act="${name}" data-index="${i}" data-wait="${w.wait_s || ''}"` +
          ` title="到点等待: 回放走到此点(到位验证之后)停留 N 秒再走剩余段 —— 真空触发点同点配了等待时顺序=到点→等→触发真空;点我输入秒数,0=取消"` +
          ` style="cursor:pointer;">${w.wait_s ? '⏱' + w.wait_s + 's' : '⏱等'}</span>` +
          `<span class="muted" style="min-width:180px;">[${p.map(v => Math.round(v * 1000)).join(', ')}]mm</span>` +
          `<span class="muted" style="flex:1;min-width:120px;">${(w.created || '').slice(5)}${w.updated ? ' ↩' + w.updated.slice(5) : ''}</span>` +
          `<button data-op="wpow" data-arm="${arm}" data-act="${name}" data-index="${i}" title="移臂到此点要改的姿态后点我,用当前位姿覆盖点${i + 1}">↩覆盖</button>` +
          `<button data-op="wpdel" data-arm="${arm}" data-act="${name}" data-index="${i}" title="删除点${i + 1}">✕删</button>` +
          `<button data-op="wpmv" data-arm="${arm}" data-act="${name}" data-index="${i}" data-offset="-1"${i === 0 ? ' disabled' : ''} title="点${i + 1} 前移一位">↑</button>` +
          `<button data-op="wpmv" data-arm="${arm}" data-act="${name}" data-index="${i}" data-offset="1"${i === a.waypoints.length - 1 ? ' disabled' : ''} title="点${i + 1} 后移一位">↓</button>`;
        line.dataset.wp = `${name}|L|0|${i}`;
        const dbg = flDbgBits(arm, name, 'L', false, i);
        if (dbg) line.innerHTML += dbg;
        sub.appendChild(line);
      });
      el.appendChild(sub);
    }
    flAppendAfter(el, arm, name, r, seps);   // ⇣ 分隔行 + 自动步骤标注
  }
  flAppendTail(el, arm, r);
}

async function flHandleAction(e) {
  const btn = e.target.closest('[data-op]');
  if (!btn) return;
  const arm = btn.dataset.arm, act = btn.dataset.act, op = btn.dataset.op;
  const row = btn.closest('.row');
  const evSel = row.querySelector('[data-op="vev"]');
  const atSel = row.querySelector('[data-op="vat"]');
  const kIn = row.querySelector('[data-op="vk"]');
  try {
    const bin = btn.dataset.bin || 'L';       // 双仓: L=左仓 / R=右仓尾段
    // 分层放料(仅 B4,2026-12-10): data-low="1" 的按钮 = 该仓『第 1 次(低位)』列;
    // 其余按钮 data-low="0"(原点位=高位;请求体带 low:false,旧后端会忽略)
    const low = btn.dataset.low === '1';
    const binName = bin === 'R' ? '➡右仓' : '⬅左仓';
    const where = low ? `${binName}『第 1 次(低位)』的` : '';
    if (op === 'twolevel') {
      // B4 分层放料开关(按仓): 勾选即保存,两个仓的勾选状态一起写;对下次启动生效
      if (e.type !== 'change') return;
      const tl = {};
      btn.closest('.row').querySelectorAll('[data-op="twolevel"]')
        .forEach(c => { tl[c.dataset.bin] = c.checked; });
      await API.flConfigSet({ armright: { bins: { two_level: tl } } });
      toast(`${binName}分层放料已${btn.checked ? '启用' : '停用'}(对下次启动生效)`, 'success');
      flRefresh();
      return;
    }
    if (op === 'add') {
      const r = await API.flWpAdd(arm, act, bin, low);
      toast(low ? `已加${binName}『第 1 次(低位)』路点(共 ${r.count} 点)`
               : `已加${bin === 'R' ? '右仓尾段' : ''}路点(共 ${r.count} 点)`, 'success');
      flRefresh();
    } else if (op === 'del') {
      const r = await API.flConfigGet();
      const a2 = r.config.arms[arm].actions[act];
      const n = low ? ((((a2.bins || {}).low || {})[bin]) || []).length
        : bin === 'R'
        ? ((a2.bins || {}).tail || []).length : a2.waypoints.length;
      if (!n) return toast('没有路点', '');
      await API.flWpDelLast(arm, act, n - 1, bin, low);
      flRefresh();
    } else if (op === 'clear') {
      const q = low ? `清空 ${act} 的${binName}『第 1 次(低位)』路点?(高位原点位不动)`
        : bin === 'R' ? `清空 ${act} 的右仓尾段?(左仓路线不动)` : '';
      if (q && !confirm(q)) return;
      await API.flWpClear(arm, act, bin, low);
      flRefresh();
    } else if (op === 'split') {
      if (e.type !== 'change') return;
      await API.flBinSplit(arm, act, +btn.value || 0);
      toast(`${act.split('_')[0]} 共享前缀已存(前 ${+btn.value || 0} 点两仓共用)`,
            'success');
      flRefresh();
    } else if (op === 'wpow') {
      const i = +btn.dataset.index;
      if (!confirm(`用当前臂位姿覆盖 ${act} 的${where}点${i + 1}?(其余点不动)` + flDbgNote(arm))) return;
      const r = await API.flWpOverwrite(arm, act, i, bin, low);
      toast(`点${i + 1} 已覆盖为当前位姿`, 'success');
      flRefresh();
    } else if (op === 'wpdel') {
      const i = +btn.dataset.index;
      if (!confirm(`删除 ${act} 的${where}点${i + 1}?`)) return;
      await API.flWpDelLast(arm, act, i, bin, low);
      flRefresh();
    } else if (op === 'wpmv') {
      await API.flWpMove(arm, act, +btn.dataset.index, +btn.dataset.offset, bin, low);
      flRefresh();
    } else if (op === 'wpc') {
      const i = +btn.dataset.index;
      const on = btn.classList.contains('on');
      await API.flCenterMark(arm, act, i, !on, bin, low);
      toast(`点${i + 1} ${on ? '取消中点' : '已标中点'}`, 'success');
      flRefresh();
    } else if (op === 'wpw') {
      const i = +btn.dataset.index;
      const v = prompt(`回放走到点${i + 1} 后等待几秒?(0 或留空=取消等待)`,
                       btn.dataset.wait || '1');
      if (v === null) return;                    // 关掉输入框=不改
      const s = parseFloat(v);
      if (Number.isNaN(s) || s < 0 || s > 60)
        return toast('秒数需在 0~60 之间', 'error');
      await API.flWpWait(arm, act, i, s, bin, low);
      toast(`点${i + 1} ${s > 0 ? `到点等 ${s}s` : '取消等待'}`, 'success');
      flRefresh();
    } else if (op === 'title') {
      if (e.type !== 'change') return;          // 只在失焦/回车时存
      const t = btn.value.trim();
      if (!t) return toast('步骤说明不能为空', 'error');
      await API.flTitle(arm, act, t);
      toast(`${act.split('_')[0]} 说明已更新`, 'success');
    } else if (op === 'play') {
      await API.flPlay(arm, act, bin, low);
      toast(`试跑启动${low ? `(${binName}·第 1 次(低位))` : bin === 'R' ? '(右仓路线)' : ''}`
            + '(段间可停)', 'success');
      flPoll(true);
    } else if (op === 'lin') {
      // 动作『直线到达』开关: 勾选即保存(只有 change 事件才存;click 先到,直接放过)
      if (e.type !== 'change') return;
      try {
        await API.flLinear(arm, act, btn.checked);
      } catch (err) {
        btn.checked = !btn.checked;          // 没存上就弹回原状
        throw err;
      }
      toast(`${act.split('_')[0]} ${btn.checked ? '已改为直线到达: 各路点走笛卡尔直线'
                                         : '已改回关节回放'}(对下次回放生效)`, 'success');
    } else if (op === 'dbggo') {
      // 点位调试「到这」: 走到该点流水线实跑的位置并停住(后台执行, 1 秒轮询刷新读数)
      const r = await API.flDbgGoto(arm, act, +btn.dataset.index, bin, low);
      toast(r.note || '已出发', r.moved === false ? '' : 'success');
      flDbgTick();
    } else if (op === 'vev' || op === 'vat' || op === 'vk') {
      const ev = evSel.value;
      const at = atSel.value === 'k' ? String(Math.max(0, +kIn.value || 0))
                                     : atSel.value;
      await API.flVac({ arm, action: act, event: ev, at });
      toast('真空触发已存', 'success');
    }
  } catch (err) { toast(err.message, 'error'); }
}
document.getElementById('flActsLeft')
  .addEventListener('change', flHandleAction);
document.getElementById('flActsLeft')
  .addEventListener('click', flHandleAction);
document.getElementById('flActsRight')
  .addEventListener('change', flHandleAction);
document.getElementById('flActsRight')
  .addEventListener('click', flHandleAction);

// ===== 点位调试(2026-12-22): 逐点停到含启动 Δ 的实跑位置 → 微调 → 扣 Δ 记录 =====
// 后端 flow_debug.py。每臂一条调试栏(index.html 里的静态标记,这里只填内容)+ 路点行上的
// 「到这」(flDbgBits)。配置载荷里没有 debug 块 = 网页服务还没重启到新版: 整条栏不出、
// 路点行不加东西,其余行为与以前完全一样。
const FL_DBG_ARMS = ['armleft', 'armright'];
let flDbgLast = {};          // 臂 -> 上次轮询到的会话形态串;变了才重画调试栏和动作列表
let flDbgSeen = {};          // 臂 -> 已经提示过的自动退出时刻
let flDbgPolling = false;
let flDbgTickN = 0;

function flDbgSide(arm) { return arm === 'armleft' ? 'L' : 'R'; }
function flDbgName(arm) { return arm === 'armleft' ? '左臂' : '右臂'; }
function flDbgAnyLive() {
  const ss = (flCfg && flCfg.debug && flCfg.debug.sessions) || {};
  return FL_DBG_ARMS.some(a => ss[a] && ss[a].state !== 'closed');
}

// 会话形态串: 状态/忙闲/能否沿用/Δ 变了才算变(读数和日志每拍都刷,不走这里)
function flDbgSig(d) {
  const out = {};
  for (const arm of FL_DBG_ARMS) {
    const ss = (d.sessions || {})[arm];
    out[arm] = ss ? [ss.state, ss.busy ? 1 : 0, ss.can_adopt ? 1 : 0, ss.n_lists || 0,
                    (ss.delta_mm || []).join(','), ss.error || ''].join('|') : '';
  }
  return out;
}

function flDbgStateText(arm, ss, exp) {
  if (!ss) {
    return exp
      ? '未进调试: 试跑/覆盖用的都是不含 PBVS Δ 的原示教点(流水线实跑位置比它们偏一个启动 Δ)。调点位请先点「开始调试·带 PBVS」'
      : '未进调试(本臂启动流水线不做 PBVS)。要逐点停着调, 点「开始调试·不开 PBVS」';
  }
  const when = ss.calibrated_at ? ` · 定标于 ${ss.calibrated_at.slice(11, 19)}` : '';
  const adopt = ss.can_adopt ? ' · 右臂已定标: 可点「沿用右臂Δ」换成右臂的' : '';
  if (ss.state === 'calibrating') return '定标中: 臂回观察位 → 测码 → 修正, 约十秒, 请勿动其它按钮…';
  if (ss.state === 'failed') return `调试失败: ${ss.error || '未知原因'}(臂停在当前位) —— 排除后点「重新定标」`;
  if (ss.delta_mm != null) {
    const rot = ss.rot_deg != null ? ` · 转 ${ss.rot_deg}°(绕基座 [${ss.rot_axis.join(', ')}])` : '';
    return `调试中 · Δ = [${ss.delta_mm.join(', ')}] mm${rot}${when}${ss.adopted ? ' · 沿用自右臂' : ''}${adopt} —— 「到这」停在实跑位置, 「覆盖」自动扣掉 Δ 再存; 定标之后整机(底盘/升降/腰)不能挪`;
  }
  return `调试中 · 不带 Δ${when} —— ${ss.hint || '到点/覆盖都按原示教'}${adopt}`;
}

function flDbgRender() {
  const d = flCfg && flCfg.debug;
  for (const arm of FL_DBG_ARMS) {
    const k = flDbgSide(arm);
    const bar = document.getElementById('flDbg' + k);
    if (!bar) continue;
    if (!d) { bar.style.display = 'none'; continue; }      // 旧后端: 整条栏不出
    bar.style.display = '';
    const ss = (d.sessions || {})[arm] || null;
    const live = !!(ss && ss.state !== 'closed');
    const busy = !!(ss && ss.busy);
    const show = (op, vis) => bar.querySelectorAll(`[data-op="${op}"]`).forEach(b => { b.hidden = !vis; });
    bar.querySelectorAll('[data-op="dbgstart"]').forEach(b => {
      b.hidden = live || (b.dataset.pbvs === '1' && !(d.expected || {})[arm]);
    });
    show('dbgrecal', !!(live && ss.pbvs));
    show('dbgadopt', !!(live && ss.can_adopt));
    show('dbgstop', live);
    show('dbgexit', live);
    const stopBtn = bar.querySelector('[data-op="dbgstop"]');
    if (stopBtn) stopBtn.disabled = !busy;
    const recalBtn = bar.querySelector('[data-op="dbgrecal"]');
    if (recalBtn) recalBtn.disabled = busy;
    const st = document.getElementById('flDbgState' + k);
    if (st) st.textContent = flDbgStateText(arm, ss, !!(d.expected || {})[arm]);
    const pad = document.getElementById('flDbgPad' + k);
    if (pad) pad.hidden = !(live && ss.state === 'ready');
    const lg = document.getElementById('flDbgLog' + k);
    if (lg) lg.hidden = !live;
    const rd0 = document.getElementById('flDbgRead' + k);
    if (rd0 && !(live && ss.state === 'ready')) rd0.textContent = '';   // 会话结束: 读数别留旧的
  }
}

function flDbgPointName(arm, t) {
  const a = (flCfg && flCfg.config && flCfg.config.arms[arm].actions[t.action]) || {};
  const bins = a.bins || {};
  const split = (t.bin === 'R' && !t.low) ? (+bins.split || 0) : 0;
  return `${t.action.split('_')[0]} ${t.bin === 'R' ? '右仓' : ''}${t.low ? '低位' : ''}点${split + t.index + 1}`;
}

// 一拍状态: 读数 / 日志 / 所在点高亮每拍都刷(点动中臂在动);会话形态变了才重画调试栏与动作列表
function flDbgLive(d) {
  const sig = flDbgSig(d);
  let redraw = false;
  for (const arm of FL_DBG_ARMS) {
    const k = flDbgSide(arm);
    const ss = (d.sessions || {})[arm] || null;
    if (flDbgLast[arm] !== sig[arm]) {
      const was = flDbgLast[arm];
      flDbgLast[arm] = sig[arm];
      const lx = (d.last_exit || {})[arm];       // 会话自动失效: 原因只提示一次
      if (was && !ss && lx && flDbgSeen[arm] !== lx.at) {
        flDbgSeen[arm] = lx.at;
        toast(`${flDbgName(arm)}点位调试已自动结束: ${lx.reason}`, 'error');
      }
      redraw = true;
      if (flCfg && flCfg.debug) flCfg.debug = d;  // 路点行的「到这」/实跑坐标跟着会话形态走
    }
    const rd = document.getElementById('flDbgRead' + k);
    if (rd) {
      let t = '';
      if (ss && ss.pose) {
        t = `当前 [${ss.pose.pos_mm.join(', ')}] mm`;
        if (ss.at) t += ` · 停在 ${flDbgPointName(arm, ss.at)}`;
        if (ss.offset_mm && ss.target) {
          t += ` · 离 ${flDbgPointName(arm, ss.target)} 实跑位 (${ss.offset_mm.join(', ')}) mm, 共 ${Math.hypot(...ss.offset_mm).toFixed(1)} mm`;
          if (ss.offset_deg) t += `, 姿态差 ${ss.offset_deg}°`;
        }
      } else if (ss && ss.state === 'ready') {
        t = '(读不到臂的位置: 机器人未连接?)';
      }
      rd.textContent = t;
    }
    const lg = document.getElementById('flDbgLog' + k);
    if (lg && ss) {
      const lines = (ss.lines || []).join('\n');
      if (lg.textContent !== lines && lg.textContent !== (lines || '-')) {
        lg.textContent = lines || '-';
        lg.scrollTop = lg.scrollHeight;
      }
    }
    const atId = ss && ss.at ? ss.at.id : '';
    document.querySelectorAll('[data-wp]').forEach(el => {
      el.style.background = (atId && el.dataset.wp === atId) ? '#15321f' : '';
    });
  }
  if (redraw) { flDbgRender(); flRefresh(); }
}

async function flDbgTick() {
  if (flDbgPolling) return;
  if (!flCfg || !flCfg.debug) return;            // 旧后端: 整个功能不出
  if (!flDbgAnyLive() && (++flDbgTickN % 5)) return;   // 没有会话时 5 秒看一次
  flDbgPolling = true;
  try {
    const d = await API.flDbgStatus();
    if (d && typeof d === 'object' && d.sessions) flDbgLive(d);
  } catch (e) {
    // 网页服务重启中 / 旧后端 404: 下一拍再试。打到控制台留痕 —— 这一拍没走完的话
    // 读数和重画都会停在半路, 现场排查全靠它(2026-12-22 写测试时被静默吞过一次)
    console.error('[点位调试] 状态轮询出错', e);
  } finally { flDbgPolling = false; }
}

async function flDbgJog(arm, k, key) {
  // 与「笛卡尔移动」页同一对接口, 单击单步
  const frame = document.getElementById('flDbgFrame' + k).value;
  const sign = key.endsWith('+') ? 1 : -1;
  const axis = key.slice(0, -1);
  if (axis.length === 2) {
    const step = +document.getElementById('flDbgRot' + k).value || 1;
    await API.cartRotate({ arm, axis, angle_deg: sign * step, frame });
  } else {
    const step = (+document.getElementById('flDbgStep' + k).value || 2) / 1000;
    await API.cartJog({ arm, axis, distance: sign * step, frame, step_m: step });
  }
}

async function flDbgHandle(e) {
  const btn = e.target.closest('[data-op]');
  if (!btn) return;
  const arm = btn.dataset.arm, op = btn.dataset.op, k = flDbgSide(arm);
  const name = flDbgName(arm);
  const pbvsQ = `${name}将回观察位做一次启动 PBVS 定标(回观察位 → 测码 → 修正, 约十秒, 臂会动;与流水线启动时是同一段过程),之后「到这」停在含 Δ 的实跑位置、「覆盖」自动扣掉 Δ 再存。确认臂周无障碍物后继续?`;
  try {
    if (op === 'dbgstart') {
      const pbvs = btn.dataset.pbvs === '1';
      const q = pbvs ? pbvsQ
        : `${name}进入点位调试(不开 PBVS): 臂不动,「到这」停在原示教点、「覆盖」按当前位姿原样记(第一次录位置用)。继续?`;
      if (!confirm(q)) return;
      await API.flDbgStart(arm, pbvs);
      toast(pbvs ? `${name}点位调试: 定标中…(臂会动)` : `${name}点位调试已开始(不开 PBVS)`, 'success');
    } else if (op === 'dbgrecal') {
      if (!confirm(pbvsQ)) return;
      await API.flDbgStart(arm, true);
      toast(`${name}重新定标中…(臂会动)`, 'success');
    } else if (op === 'dbgadopt') {
      await API.flDbgAdopt(arm);
      toast(`${name}已沿用右臂定标出的 Δ(臂没动)`, 'success');
    } else if (op === 'dbgstop') {
      const r = await API.flDbgStop(arm);
      toast(r.note || '已请求停止', 'success');
    } else if (op === 'dbgexit') {
      await API.flDbgExit(arm);
      toast(`${name}已退出点位调试`, 'success');
    } else if (op === 'dbgjog') {
      await flDbgJog(arm, k, btn.dataset.key);
    }
  } catch (err) { toast(err.message, 'error'); }
  flDbgTick();
  if (op !== 'dbgjog' && op !== 'dbgstop') flRefresh();
}
document.getElementById('flDbgL')?.addEventListener('click', flDbgHandle);
document.getElementById('flDbgR')?.addEventListener('click', flDbgHandle);
document.getElementById('flRefresh').addEventListener('click', flRefresh);

// ── 流水线方案(多方案独立保存):切换/新建/删除 ──────────────────
document.getElementById('flFlowSel').addEventListener('change', async (e) => {
  const name = e.target.value;
  if (!flCfg || !flCfg.flows || name === flCfg.flows.active) return;
  if (!confirm(`切换到方案「${name}」?页面与示教/试跑全部改用该方案`)) {
    e.target.value = flCfg.flows.active; return;
  }
  try {
    flRender(await API.flFlowSwitch(name));
    toast(`已切换到「${name}」`, 'ok');
  } catch (err) { toast(err.message, 'error'); e.target.value = flCfg.flows.active; }
});

async function flFlowNew(blank) {
  const def = blank ? '流水线2' : `${flCfg?.flows?.active || '流水线1'}-副本`;
  const name = prompt(blank ? '新方案名称(空白骨架,只有默认参数):' : `新方案名称(整案克隆「${flCfg?.flows?.active || ''}」):`, def);
  if (name === null) return;
  try {
    const r = blank ? await API.flFlowCreate(name, '') : await API.flFlowCreate(name);
    flRender(r);
    toast(`已新建并切换到「${r.flows.active}」`, 'ok');
  } catch (err) { toast(err.message, 'error'); }
}

document.getElementById('flFlowNew').addEventListener('click', () => flFlowNew(false));
document.getElementById('flFlowNewBlank').addEventListener('click', () => flFlowNew(true));
document.getElementById('flFlowDel').addEventListener('click', async () => {
  const name = flCfg?.flows?.active;
  if (!name) return;
  if (!confirm(`删除方案「${name}」?路点/参数/对准参考一并删除,不可恢复`)) return;
  try {
    const r = await API.flFlowDel(name);
    await flRefresh();
    toast(`已删除「${name}」,当前「${r.active}」`, 'ok');
  } catch (err) { toast(err.message, 'error'); }
});

document.getElementById('flSaveCfg').addEventListener('click', async () => {
  try {
    await API.flConfigSet({
      gate: { mode: document.getElementById('flGateMode').value,
              tol_xy_mm: +document.getElementById('flTolXY').value,
              tol_z_mm: +document.getElementById('flTolZ').value,
              max_corr_mm: +document.getElementById('flMaxCorr').value,
              tol_yaw_deg: +document.getElementById('flTolYaw').value || 1,
              max_corr_deg: +document.getElementById('flMaxCorrDeg').value || 10,
              iterations: +document.getElementById('flIter').value,
              frames: +document.getElementById('flFrames').value,
              share_startup: document.getElementById('flShareStartup').checked,
              left_wait_cal: document.getElementById('flLeftWaitCal').checked,
              left_cal_speed_pct: +document.getElementById('flLeftCalSpeed').value || 0,
              rot_propagate: document.getElementById('flRotProp').checked,
              rot_axis: document.getElementById('flRotAxis').value,
              rot_min_deg: +document.getElementById('flRotMin').value || 0.5,
              ignore_y: document.getElementById('flIgnoreY').checked },
    });
    toast('闸门参数已存', 'success');
    flRefresh();
  } catch (e) { toast(e.message, 'error'); }
});

// 启用/停用 PBVS 对准(逐站,立即生效:只影响下一次启动的流水线)
const flEnToggle = (arm, which, el, label) =>
  el.addEventListener('change', async () => {
    try {
      await API.flConfigSet({ [arm]: { [which]: { enabled: el.checked } } });
      toast(`${label} PBVS 对准已${el.checked ? '启用' : '停用'}`
            + (el.checked ? '' : '(该站按示教回放,不测码不修正)'), 'success');
      flRefresh();
    } catch (e) { el.checked = !el.checked; toast(e.message, 'error'); }
  });
flEnToggle('armleft', 'align', document.getElementById('flEnL'), '左臂·中间件');
flEnToggle('armright', 'align', document.getElementById('flEnR1'), '右臂·中间件');
flEnToggle('armright', 'align2', document.getElementById('flEnR2'), '右臂·料仓');

// 左臂跳过视觉吸取(只测 PBVS/放料位用;立即保存:只影响下一次启动的流水线)
document.getElementById('flSkipPickL').addEventListener('change', async (e) => {
  const el = e.target;
  try {
    await API.flConfigSet({ armleft: { skip_pick: el.checked } });
    toast(`左臂视觉吸取已${el.checked ? '跳过(A1 到位后直接去 A2,仅用于测 PBVS/放料位)' : '恢复'}`, 'success');
    flRefresh();
  } catch (err) { el.checked = !el.checked; toast(err.message, 'error'); }
});

// 左臂颠倒袋自动转正(只影响下一次启动的流水线;立即保存)
document.getElementById('flUprightL').addEventListener('change', async (e) => {
  const el = e.target;
  try {
    await API.flConfigSet({ armleft: { upright_fix: { enabled: el.checked } } });
    toast(el.checked
      ? '颠倒袋自动转正已启用: 检测到袋头朝下的袋,A2 点1→点2 段里只转 J7 −180°(首次实跑请低速)'
      : '颠倒袋自动转正已关闭', 'success');
    flRefresh();
  } catch (err) { el.checked = !el.checked; toast(err.message, 'error'); }
});

document.getElementById('flSaveMkL').addEventListener('click', async () => {
  try {
    await API.flConfigSet({
      armleft: { align: {
        marker: flMarker('flLMkType', 'flLMkId', 'flLMkData'),
        marker_size_mm: +document.getElementById('flLMkSize').value } } });
    toast('左臂码参数已存', 'success');
  } catch (e) { toast(e.message, 'error'); }
});

document.getElementById('flSaveMkR').addEventListener('click', async () => {
  try {
    await API.flConfigSet({
      armright: {
        align: { marker: flMarker('flRMk1Type', 'flRMk1Id', 'flRMk1Data'),
                 marker_size_mm: +document.getElementById('flRMk1Size').value },
        align2: { marker: flMarker('flRMk2Type', 'flRMk2Id', 'flRMk2Data'),
                  marker_size_mm: +document.getElementById('flRMk2Size').value } } });
    toast('右臂码参数已存', 'success');
  } catch (e) { toast(e.message, 'error'); }
});

// ── 裁剪机构(Jetson 推杆+升降台,流水线3)── 配置渲染 + 手动联调 ──
const FL_PHASE_LABEL_CUTTER = {
  A1_transfer: 'A1 吸取位', A2_place: 'A2 放料正上方',
  B1_approach: 'B1 到升降台',
  B2_pick: 'B2 夹取两摞', wait_empty: '等右臂取走', wait_filled: '等两摞就绪',
  cutter_home: '升降回零(最高)', cutter_lift_mid: '升降→中间点',
  cutter_push1: '推①联动降', cutter_wait_push1: '等推①回位',
  cutter_wait_push2: '等上轮推②回位',
  cutter_push2: '推②联动升',
};
const FL_PHASE_LABEL_NORMAL = {
  A1_transfer: 'A1 转移', A2_place: 'A2 放中间件', B1_approach: 'B1 到中间件',
  B2_pick: 'B2 取料',
  wait_empty: '等中间件空', wait_filled: '等中间件有料',
};
function flCutterRender(cfg) {
  const c = (cfg && cfg.cutter) || {};
  document.getElementById('flCutEn').checked = !!c.enabled;
  document.getElementById('flCutSim').checked = !!c.sim;
  document.getElementById('flCutUrl').value = c.ws_url || '';
  document.getElementById('flCutMid').value = c.middle_revs ?? 11;
  document.getElementById('flCutSpd').value = c.push_speed_rpm ?? 0;
  const flCr = document.getElementById('flCutRetry');   // 去程丢步后重推速度 %推速(2026-12-09)
  if (flCr) flCr.value = c.retry_speed_pct ?? 50;
  document.getElementById('flCutLspd').value = c.lift_speed_rpm ?? 0;
  flCutLspdHint();
  Object.assign(FL_PHASE_LABEL, FL_PHASE_LABEL_NORMAL);
  if (c.enabled) Object.assign(FL_PHASE_LABEL, FL_PHASE_LABEL_CUTTER);
  // 裁剪机构测试只对裁剪方案有意义(后端同样会拦);按**已保存**的配置点亮
  const cutBtn = document.getElementById('flStartCut');
  if (!cutBtn.dataset.onTip) cutBtn.dataset.onTip = cutBtn.title;   // 存原始提示
  cutBtn.disabled = !c.enabled;
  cutBtn.title = c.enabled ? cutBtn.dataset.onTip :
    '当前方案未启用裁剪机构: 先在上方「✂️ 裁剪机构」卡勾选「启用裁剪编排」并保存,或把流水线方案切到裁剪方案(如流水线3)';
}
// 升速输入框旁的即时提醒(2026-11-26): 实测升降 >300 r/min 会堵转 —— 只提醒不拦
function flCutLspdHint() {
  const el = document.getElementById('flCutLspd');
  const w = document.getElementById('flCutLspdWarn');
  if (!el || !w) return;
  w.textContent = (+el.value || 0) > 300 ? ' ⚠ 实测超过300会堵转,先单步试' : '';
}
const flCutLspdEl = document.getElementById('flCutLspd');
if (flCutLspdEl) flCutLspdEl.addEventListener('input', flCutLspdHint);
document.getElementById('flCutSave').addEventListener('click', async () => {
  try {
    // 升速高于实测堵转值: 保存前确认一次(防手滑; 想试高速点确定即可,后端不拦)
    const lv = +document.getElementById('flCutLspd').value || 0;
    if (lv > 300 && !confirm(`升降速度 ${lv} r/min 高于实测堵转值 300,联动升/降可能中途堵转停线。\n确定保存吗?(建议先用下面的手动按钮单步试)`)) return;
    const flCrEl = document.getElementById('flCutRetry');   // 页面缓存没跟上(没这个框)就不带这项
    await API.flConfigSet({ cutter: {
      enabled: document.getElementById('flCutEn').checked,
      sim: document.getElementById('flCutSim').checked,
      ws_url: document.getElementById('flCutUrl').value.trim(),
      middle_revs: +document.getElementById('flCutMid').value,
      push_speed_rpm: +document.getElementById('flCutSpd').value,
      lift_speed_rpm: +document.getElementById('flCutLspd').value,
      ...(flCrEl ? { retry_speed_pct: +flCrEl.value } : {}) } });
    toast('裁剪机构配置已存(速度项对手动按钮和下次启动都生效)', 'success');
    flRefresh();
  } catch (e) { toast(e.message, 'error'); }
});
const flCutOut = document.getElementById('flCutOut');
function flCutLog(s) {
  flCutOut.textContent = `[${new Date().toTimeString().slice(0, 8)}] ${s}`;
}
let flCutBusy = false;
async function flCutCmd(cmd, revs, label, urgent) {
  if (flCutBusy && !urgent) {
    toast('上一条裁剪指令还没回(每次只执行一个动作;全停不受限)', 'error');
    return;
  }
  if (!urgent && !confirm(`真动裁剪机构: ${label || cmd} ?`)) return;
  flCutBusy = true;
  flCutLog(`▶ ${label || cmd} 已发,等动作完成…`);
  try {
    const r = await API.flCutterCmd({ cmd, revs });
    flCutLog(`✓ ${label || cmd} 完成: ${JSON.stringify(r.done)}`);
  } catch (e) {
    flCutLog(`✗ ${label || cmd}: ${e.message}`);
    toast(e.message, 'error');
  } finally { flCutBusy = false; }
}
document.getElementById('flCutProbe').addEventListener('click', async () => {
  try {
    const r = await API.flCutterStatus();
    flCutLog(`连接正常${r.sim ? '(SIM)' : ''} @${r.url}: ${JSON.stringify(r.status)}`);
  } catch (e) { flCutLog(`✗ 不可达: ${e.message}`); }
});
document.getElementById('flCutTop').addEventListener('click', () => flCutCmd('lift_highest'));
document.getElementById('flCutLow').addEventListener('click', () => flCutCmd('lift_lowest'));
const flCutStepRevs = () => +document.getElementById('flCutRevs').value || 1;
document.getElementById('flCutUpN').addEventListener('click', () => flCutCmd('lift_up_revs', flCutStepRevs()));
document.getElementById('flCutDnN').addEventListener('click', () => flCutCmd('lift_down_revs', flCutStepRevs()));
document.getElementById('flCutMidGo').addEventListener('click', () => flCutCmd('lift_middle'));
document.getElementById('flCutPush').addEventListener('click', () => flCutCmd('push'));
document.getElementById('flCutPushD').addEventListener('click', () => flCutCmd('push_lift_down'));
document.getElementById('flCutPushU').addEventListener('click', () => flCutCmd('push_lift_up'));
document.getElementById('flCutValveOn').addEventListener('click', () => flCutCmd('valve_on', null, '吸盘阀通电(吸)'));
document.getElementById('flCutValveOff').addEventListener('click', () => flCutCmd('valve_off', null, '吸盘阀断电(放)'));
document.getElementById('flCutStop').addEventListener('click', () => flCutCmd('stop', null, '全停', true));

// 动作间夹爪整形: 渲染 + 保存
function flRenderGrips(r) {
  const el = document.getElementById('flGripList');
  if (!el) return;
  el.innerHTML = '';
  const names = { armleft: '左臂', armright: '右臂' };
  for (const [arm, slots] of Object.entries(r.post_grip_slots || {})) {
    const pg = (r.config.arms[arm].post_grippers) || {};
    const h = document.createElement('h4');
    h.style.cssText = 'margin:6px 0 2px;';
    h.textContent = names[arm] || arm;
    el.appendChild(h);
    for (const [slot, hint] of Object.entries(slots)) {
      const g = pg[slot] || { enabled: false, position: 300, velocity: 500, wait_s: 1 };
      const row = document.createElement('div');
      row.className = 'row';
      row.style.cssText = 'margin:2px 0;align-items:center;flex-wrap:wrap;gap:6px;';
      row.innerHTML =
        `<span class="muted" style="min-width:110px;">${hint}</span>` +
        `<label><input type="checkbox" data-g="${arm}|${slot}|on" ${g.enabled ? 'checked' : ''}/> 启用</label>` +
        `<label>开口 <input type="number" min="0" max="1000" step="10" value="${g.position}" size="4" data-g="${arm}|${slot}|pos"/></label>` +
        `<label>速度 <input type="number" min="100" max="1000" step="50" value="${g.velocity}" size="4" data-g="${arm}|${slot}|vel"/></label>` +
        `<label>等待s <input type="number" min="0" max="10" step="0.5" value="${g.wait_s}" size="3" data-g="${arm}|${slot}|wait"/></label>` +
        `<button class="primary" data-gsave="${arm}|${slot}">💾</button>`;
      el.appendChild(row);
    }
  }
}

document.getElementById('flGripList').addEventListener('click', async (e) => {
  const btn = e.target.closest('[data-gsave]');
  if (!btn) return;
  const [arm, slot] = btn.dataset.gsave.split('|');
  const q = s => document.querySelector(`[data-g="${arm}|${slot}|${s}"]`);
  try {
    await API.flConfigSet({ [arm]: { post_grippers: {
      [slot]: { enabled: q('on').checked,
                position: +q('pos').value || 0,
                velocity: +q('vel').value || 500,
                wait_s: +q('wait').value || 0 } } } });
    toast(`夹爪整形(${slot})已存`, 'success');
  } catch (err) { toast(err.message, 'error'); }
});

async function flDoRef(arm, which, infoId, snapId) {
  try {
    const r = await API.flRefRecord(arm, which);
    toast(`${which} 参考已记录(Δ0=${r.ref.p_base})`, 'success');
    flRefresh();
  } catch (e) { toast(e.message, 'error'); }
}

async function flDoTest(arm, which) {
  try {
    const r = await API.flAlignTest(arm, which);
    const yaw = r.dyaw_cam_deg != null ? ` Δθ=${r.dyaw_cam_deg}°` : '';
    const rot = r.drot_deg != null && r.drot_deg > 0.5
      ? ` 码转${r.drot_deg}°绕[${r.drot_axis}]` : '';
    toast(`${which}: ${r.key} Δ=[${r.delta_mm}]mm${yaw}${rot} z=${r.z_cam_mm}mm → ${r.verdict}`,
          r.verdict.startsWith('PASS') ? 'success' : 'error');
  } catch (e) { toast(e.message, 'error'); }
}

async function flDoGoto(arm, which) {
  const label = arm === 'armleft' ? '左臂' : '右臂';
  if (!confirm(`${label} 将按记录参考时的关节位回到${which === 'align' ? '中间件' : '料仓'}观察位(关节回放,速度=顶栏${label}速度),到位后自动测 Δ。确认臂周无障碍物后继续?`)) return;
  toast(`${label} 回观察位中…(移动+测量约需数秒,期间勿操作)`, 'success');
  try {
    const r = await API.flAlignGoto(arm, which);
    const yaw = r.dyaw_cam_deg != null ? ` Δθ=${r.dyaw_cam_deg}°` : '';
    const rot = r.drot_deg != null && r.drot_deg > 0.5
      ? ` 码转${r.drot_deg}°绕[${r.drot_axis}]` : '';
    toast(`${which}: 已回观察位(${r.speed_pct}%) ${r.key} Δ=[${r.delta_mm}]mm${yaw}${rot} → ${r.verdict}`,
          r.verdict.startsWith('PASS') ? 'success' : 'error');
  } catch (e) { toast(e.message, 'error'); }
}

async function flDoFix(arm, which) {
  const label = arm === 'armleft' ? '左臂' : '右臂';
  const where = which === 'align' ? '中间件' : '料仓';
  if (!confirm(`${label} 将回${where}观察位并真跑闸门:测 Δ → 超容差会实际修正(平移 ≤ max_corr;角度 ≤ 角度上限,角度修正=工具自转(绕自身Z轴,不动位置、不甩进给方向),先修角度后修平移)→ 复测收敛,修完停在修正后的位置(不回示教点)。单步验证 PBVS 用,确认臂周无障碍物后继续?`)) return;
  toast(`${label} 回观察位并修正中…(移动+测量+修正约 5~20s,期间勿操作)`, 'success');
  try {
    const r = await API.flAlignFix(arm, which);
    const g = r.gate || {};
    const detail = (g.tier === 'T0' || g.tier === 'off')
      ? g.tier : `${g.tier}${g.low_res ? '(低分辨率放行)' : ''} ` +
        `Δ=${g.dxy_mm}/${g.dz_mm}mm` +
        (g.dyaw_cam_deg != null ? ` Δθ=${g.dyaw_cam_deg}°` : '') +
        ` → 残余 ${g.resid_xy_mm}/${g.resid_z_mm}mm` +
        (g.reanchor_mm ? ` 重锚Δ=${g.reanchor_mm}mm` : '');
    toast(`${which} 修正完成: ${detail}`, 'success');
    document.getElementById('flFixOut').textContent =
      `—— ${label}·${where} ${new Date().toLocaleTimeString()} ——\n` +
      (r.log || []).join('\n');
  } catch (e) { toast(e.message, 'error'); }
}

document.getElementById('flRefL').addEventListener('click',
  () => flDoRef('armleft', 'align'));
document.getElementById('flTestL').addEventListener('click',
  () => flDoTest('armleft', 'align'));
document.getElementById('flGotoL').addEventListener('click',
  () => flDoGoto('armleft', 'align'));
document.getElementById('flFixL').addEventListener('click',
  () => flDoFix('armleft', 'align'));
document.getElementById('flRefR1').addEventListener('click',
  () => flDoRef('armright', 'align'));
document.getElementById('flObsRecR').addEventListener('click', async () => {
  try {
    const r = await API.flObsRecord('armright', 'align');
    toast(`观察位已记录(${r.obs_pose.created})—— `
          + '参考也应从这个位置录(视差基准配套)', 'success');
    flRefresh();
  } catch (e) { toast(e.message, 'error'); }
});
document.getElementById('flTestR1').addEventListener('click',
  () => flDoTest('armright', 'align'));
document.getElementById('flGotoR1').addEventListener('click',
  () => flDoGoto('armright', 'align'));
document.getElementById('flFixR1').addEventListener('click',
  () => flDoFix('armright', 'align'));
document.getElementById('flRefR2').addEventListener('click',
  () => flDoRef('armright', 'align2'));
document.getElementById('flTestR2').addEventListener('click',
  () => flDoTest('armright', 'align2'));
document.getElementById('flGotoR2').addEventListener('click',
  () => flDoGoto('armright', 'align2'));
document.getElementById('flFixR2').addEventListener('click',
  () => flDoFix('armright', 'align2'));

document.getElementById('flStart').addEventListener('click', async () => {
  try {
    const rd = parseInt(document.getElementById('flRounds').value, 10);
    await API.flStart({
      step_mode: document.getElementById('flStepMode').checked,
      rounds: (Number.isFinite(rd) && rd > 0) ? rd : null });
    toast(`流水线已启动${(Number.isFinite(rd) && rd > 0)
      ? `(${rd} 轮后自动停)` : '(连续)'}`, 'success');
    flPoll(true);
  } catch (e) { toast(e.message, 'error'); }
});
for (const [id, arms, label] of [
  ['flStartL', 'left', '左臂测试'],
  ['flStartR', 'right', '右臂测试']]) {
  document.getElementById(id).addEventListener('click', async () => {
    try {
      const rd = parseInt(document.getElementById('flRounds').value, 10);
      const n = (Number.isFinite(rd) && rd > 0) ? rd : 1;
      await API.flStart({ step_mode:
                          document.getElementById('flStepMode').checked,
                          arms, rounds: n > 1 ? n : null });
      toast(`${label}已启动(${n} 循环自动停)`, 'success');
      flPoll(true);
    } catch (e) { toast(e.message, 'error'); }
  });
}
// ✂ 裁剪机构测试(2026-11-25): 机械臂全程不动作(停用也能测),升降台/推杆按
// 流水线真实时序运动;左右臂每一步按最近几次实拍的同一步耗时占位睡过去
// (后端 flow.SimArmLoop: 编排代码与正式运行是同一段,只把碰臂的原语换成占位)。
document.getElementById('flStartCut').addEventListener('click', async () => {
  const rd = parseInt(document.getElementById('flRounds').value, 10);
  const n = (Number.isFinite(rd) && rd > 0) ? rd : null;
  const valve = document.getElementById('flCutValve').checked;
  if (!confirm('裁剪机构测试\n\n升降台/推杆会按流水线真实时序运动(回零升到最高 → 降到中间点 → 推①联动降 → 推②联动升 …),机械臂全程不动作。\n'
             + '请确认两臂已停在不干涉机构行程的位置(测试中臂不会让开)。'
             + (valve ? '\n吸盘电磁阀会同步通/断(吸嘴上若挂着料会被放下)。' : '')
             + `\n轮次: ${n ? `跑满 ${n} 轮自动停` : '连续,按「停止」结束'}。继续?`)) return;
  try {
    const r = await API.flStart({
      step_mode: document.getElementById('flStepMode').checked,
      arms: 'cutter', rounds: n, valve_real: valve });
    // 节拍来源(取自哪几次实跑、速度多少)全文在下方流水线日志第一屏,提示只报短句
    toast(`裁剪机构测试已启动(${n ? `${n} 轮后自动停` : '连续'}) · 机械臂不动作`
          + (r.valve_real ? ' · 吸盘阀同步动作' : ''), 'success');
    flPoll(true);
  } catch (e) { toast(e.message, 'error'); }
});
document.getElementById('flStop').addEventListener('click', async () => {
  try { toast((await API.flStop()).note || '已请求停止', 'success'); }
  catch (e) { toast(e.message, 'error'); }
});
document.getElementById('flStepOk').addEventListener('click', async () => {
  try { await API.flStepOk(); } catch (e) { toast(e.message, 'error'); }
});

// ---- 运行报告: 独立页 /report(第9 Tab 只留入口按钮,本页不再内嵌渲染) ----
document.getElementById('flRptOpen').addEventListener('click', () => {
  window.open('/report', '_blank');
});

function flLogBox(id, lines) {
  const el = document.getElementById(id);
  el.textContent = (lines && lines.length) ? lines.join('\n') : '-';
  el.scrollTop = el.scrollHeight;
}

async function flPoll(force) {
  if (flPolling && !force) return;
  flPolling = true;
  let idleRounds = 0;
  while (true) {
    let s = null, t = null;
    try {
      s = await API.flStatus();
      t = await API.flPlayStatus();
    } catch (e) { break; }
    flBadge(document.getElementById('flFixture'),
            s.fixture === 'FILLED', '中间件:' + (s.fixture || '-'));
    const rd = s.rounds;
    flBadge(document.getElementById('flRoundsBadge'), !!rd && rd.done > 1,
            rd && rd.done ? `轮 ${rd.done} · 首轮${rd.first_s ?? '-'}s` +
              (rd.avg_steady_s != null ? ` · 稳态均${rd.avg_steady_s}s` : '')
            : '轮:未完成');
    for (const [arm, ph, st, lg] of [
      ['armleft', 'flPhaseL', 'flStatL', 'flLogL'],
      ['armright', 'flPhaseR', 'flStatR', 'flLogR']]) {
      const a = (s.arms || {})[arm] || {};
      // 挂起(袋不可达/没有可吸目标/裁剪机构·电磁阀故障…,流水线暂停等人工):
      // 新字段 holds 是全部挂起;旧后端只有 manual_check(最早的一条)
      const waiting = (s.waiting_step && s.waiting_step[arm])
        || ((s.holds || []).some(h => h.arm === arm))
        || (s.manual_check && s.manual_check.arm === arm);
      const label = (FL_PHASE_LABEL[a.phase] || a.phase || '空闲')
        + (s.arm_sim ? '(臂占位)' : '');   // 裁剪机构测试在跑: 臂没动,只是占位
      flBadge(document.getElementById(ph), false,
              waiting ? `⏸${label}` : label);
      document.getElementById(st).textContent =
        `循环 ${a.cycles || 0} | 上次 ${a.last_cycle_s ?? '-'}s | ` +
        `均值 ${a.avg_cycle_s ?? '-'}s` +
        (a.error ? ` | ✗ ${a.error}` : '');
      flLogBox(lg, a.log);
    }
    flLogBox('flLog', s.log);
    const busy = s.running || (t && t.running);
    if (!busy) { idleRounds++; if (idleRounds > 2) break; } else idleRounds = 0;
    await new Promise(res => setTimeout(res, 1000));
  }
  flPolling = false;
}

flRefresh();
flPoll();      // 页面加载即拉一次(可能上次流水线还在跑)
flDbgTick(); setInterval(flDbgTick, 1000);   // 点位调试状态(没有会话时 5 秒一拍)

// ===== 底盘流水线协作(底盘到站 → 双臂到位姿态 → 流水线 → 双臂离开姿态 → 下一站) =====
// 后端: tour.py(编排器) / tour_store.py(配置) / app.py 的 /api/tour/*;编排与互锁都在后端,
// 浏览器关掉也继续跑。这里只做: 状态轮询渲染、路线/姿态/设置编辑、暂停点上的恢复按钮。
const TU_STEPS = [['depart_pose', '出发姿态'], ['drive', '行驶'], ['relocalize', '重定位'],
                  ['arrive_check', '到位校验'], ['arrive_pose', '到位姿态'], ['flow', '流水线'],
                  ['leave_pose', '离开姿态']];
const TU_STEP_CN = { depart_pose: '出发姿态', drive: '行驶', relocalize: '重定位',
                     arrive_check: '到位校验', arrive_pose: '到位姿态', flow: '流水线',
                     leave_pose: '离开姿态' };
// 步进条:没设「到站重定位」时不显示"重定位"这一格(它只在配置的那一站才执行)
function tuSteps() {
  const on = !!(tuCfg && tuCfg.settings && tuCfg.settings.reloc_station);
  return on ? TU_STEPS : TU_STEPS.filter(([k]) => k !== 'relocalize');
}
const TU_STATE = { idle: '未运行', running: '运行中', paused: '已暂停', stopped: '已终止', done: '已完成' };
const TU_ARM_PHASE = { ok: '到位', moving: '运动中', failed: '失败', stuck: '卡住未返回', '-': '-' };
// 暂停点上的恢复动作(后端按暂停步骤给出可选子集): t=按钮文字 c=样式 q=点击前的确认
const TU_ACTIONS = {
  retry:          { t: '↻ 重试本步', c: '' },
  retry_leg:      { t: '↻ 重新前往本站', c: '' },
  force_continue: { t: '⚠ 忽略偏差继续', c: 'warn',
                    q: '确认忽略到位偏差?\n双臂将在当前位置展开并启动流水线(请先目视确认安全)。' },
  skip_station:   { t: '⏭ 跳过本站', c: 'warn',
                    q: '跳过本站?\n跳过前请确认两臂已放料/断真空(流水线页裁剪卡 ⚡断电 / 夹爪松开)。' },
  skip_pose:      { t: '⏭ 跳过姿态直接跑流水线', c: 'warn',
                    q: '双臂不在到位姿态就直接启动流水线,确认?' },
  skip_reloc:     { t: '⏭ 跳过重定位继续', c: 'warn',
                    q: '跳过到站重定位?\n位姿未经纠偏,将按当前位姿做到位校验并继续。' },
  rerun_flow:     { t: '↻ 重跑本站流水线', c: '' },
  terminate:      { t: '■ 终止协作', c: 'danger',
                    q: '终止协作?\n终止后双臂停在原位、交人工处理(流水线中会先软停)。' },
};
let tuCfg = null;          // /api/tour/config 的 config
let tuLast = null;         // 最近一次 /api/tour/status
let tuPois = [];
let tuPolling = false;
let tuLocked = null;
const tuEl = (id) => document.getElementById(id);

function tuActive() {
  return !!(tuLast && (tuLast.state === 'running' || tuLast.state === 'paused'));
}
function tuRoute() { return (tuCfg && tuCfg.stations) || []; }
function tuDur(s) {
  s = Math.round(s || 0);
  return s < 60 ? s + 's' : Math.floor(s / 60) + 'm' + String(s % 60).padStart(2, '0') + 's';
}
function tuBadge(id, cls, text) {
  const el = tuEl(id);
  el.className = 'badge ' + cls;
  el.textContent = text;
}
function tuEsc(v) {
  return String(v == null ? '' : v).replace(/[&<>"]/g,
    c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
}
// 协作运行/暂停期间配置只读(后端同样会拒);tu-bound = 列表首尾的排序按钮本来就禁用
function tuLock(locked) {
  tuLocked = locked;
  document.querySelectorAll('#tab-tour .tu-lock').forEach(el => {
    el.disabled = locked || el.classList.contains('tu-bound');
  });
}

// ---- 状态渲染 ----
function tuRenderStatus(s) {
  const prev = tuLast ? tuLast.state : null;
  tuLast = s;
  const conn = s.conn || {};
  tuBadge('tuRobot', conn.robot ? 'on' : 'off', conn.robot ? '已连接' : '未连接');
  tuBadge('tuChassis', conn.chassis ? 'on' : 'off', conn.chassis ? '已连接' : '未连接');
  const st = s.state || 'idle';
  tuBadge('tuState', (st === 'running' || st === 'done') ? 'on' : (st === 'paused' ? 'warn' : 'off'),
          TU_STATE[st] || st);
  tuEl('tuFlowName').textContent = s.active_flow || '-';
  tuEl('tuProgress').textContent = s.stations_n
    ? `第 ${s.round || '-'}/${s.rounds || '∞'} 圈 · 第 ${s.idx || '-'}/${s.stations_n} 站`
      + (s.station ? `「${s.station}」` : '') + ` · 已完成 ${s.stations_done} 站`
    : '-';
  const pausedHere = st === 'paused' && s.paused_step === s.step;
  tuEl('tuStep').textContent = s.step
    ? (TU_STEP_CN[s.step] || s.step) + (pausedHere ? '(已暂停)' : '')
      + ((st === 'running' && s.step_elapsed_s != null) ? ` · ${tuDur(s.step_elapsed_s)}` : '')
    : '-';
  tuEl('tuElapsed').textContent = s.elapsed_s != null ? tuDur(s.elapsed_s) : '-';
  const arms = s.arms || {};
  const ap = a => TU_ARM_PHASE[arms[a]] || arms[a] || '-';
  tuEl('tuArms').textContent = `左臂 ${ap('armleft')} · 右臂 ${ap('armright')}`;
  const f = s.flow || {};
  const fp = a => ((FL_PHASE_LABEL_NORMAL && FL_PHASE_LABEL_NORMAL[a]) || (FL_PHASE_LABEL_CUTTER && FL_PHASE_LABEL_CUTTER[a]) || a || '-');
  tuEl('tuFlowBrief').textContent = (f.running || f.rounds_done || f.failed)
    ? (f.running
        ? `运行中 · 已完成 ${f.rounds_done} 轮 · 左 ${fp(f.arms && f.arms.armleft)} / 右 ${fp(f.arms && f.arms.armright)}`
        : (f.failed ? `异常停线: ${f.failed}` : `已停 · 完成 ${f.rounds_done} 轮`))
    : '-';
  const marks = s.step_marks || {};
  tuEl('tuTimeline').innerHTML = tuSteps().map(([k, cn]) => {
    const m = marks[k];
    const cls = 'tu-step' + (m ? ' ' + m : '') + ((st === 'paused' && s.paused_step === k) ? ' paused' : '');
    return `<span class="${cls}">${cn}</span>`;
  }).join('');
  const active = st === 'running' || st === 'paused';
  tuEl('tuStart').disabled = active;
  tuEl('tuPause').disabled = st !== 'running';
  tuEl('tuTerminate').disabled = !active;
  const box = tuEl('tuPauseBox');
  if (st === 'paused') {
    box.style.display = '';
    tuEl('tuPauseReason').textContent =
      `⏸ ${s.paused_reason || ''}　[暂停于:${TU_STEP_CN[s.paused_step] || s.paused_step || '-'}]`;
    const acts = tuEl('tuActions');
    acts.innerHTML = '';
    (s.resume_actions || []).forEach(a => {
      const d = TU_ACTIONS[a];
      if (!d) return;
      const b = document.createElement('button');
      b.textContent = d.t;
      b.title = d.q || '';
      if (d.c) b.className = d.c;
      b.addEventListener('click', () => tuResume(a));
      acts.appendChild(b);
    });
  } else {
    box.style.display = 'none';
  }
  if (typeof flLogBox === 'function') flLogBox('tuLog', s.log || []);
  tuRenderLive(s.recent || []);
  if (tuLocked !== active) tuLock(active);
  if (prev && prev !== st && st !== 'running') {
    toast(`协作:${TU_STATE[st] || st}`, st === 'paused' ? 'error' : (st === 'done' ? 'success' : ''));
  }
}

function tuRenderLive(rows) {
  const box = tuEl('tuLive');
  if (!rows.length) { box.innerHTML = '<p class="tu-note">暂无记录</p>'; return; }
  const cls = r => (r['结果'] === '完成' ? 'ok' : ((r['结果'] === '暂停' || r['结果'] === '恢复') ? '' : 'bad'));
  box.innerHTML = '<table><tr><th>时间</th><th>圈</th><th>#</th><th>点位</th><th>阶段</th>'
    + '<th>耗时</th><th>结果</th><th>备注</th></tr>'
    + rows.slice(-14).reverse().map(r =>
      `<tr><td>${tuEsc(r['时间'])}</td><td>${tuEsc(r['圈'])}</td><td>${tuEsc(r['序号'])}</td>`
      + `<td>${tuEsc(r['点位'])}</td><td>${tuEsc(r['阶段'])}</td><td>${tuEsc(r['耗时s'])}</td>`
      + `<td class="${cls(r)}">${tuEsc(r['结果'])}</td><td class="n">${tuEsc(r['备注'])}</td></tr>`).join('')
    + '</table>';
}

// ---- 配置: 读取/渲染/保存 ----
async function tuLoadConfig() {
  try {
    const d = await API.tuConfigGet();
    tuCfg = d.config;
    tuFillSettings();
    tuRenderFlows(d.flows || {});
    tuRenderRoute();
    tuRenderPoses();
    tuRenderStaticReady(d.readiness);
    return true;
  } catch (e) {
    toast('读取协作配置失败: ' + e.message, 'error');
    return false;
  }
}
async function tuSave(patch) {
  try {
    const d = await API.tuConfigSet(patch);
    tuCfg = d.config;
    tuRenderRoute();
    tuRenderPoses();
    tuRenderStaticReady(d.readiness);
    return true;
  } catch (e) {
    toast('保存失败: ' + e.message, 'error');
    tuLoadConfig();
    return false;
  }
}
function tuFillSettings() {
  const S = tuCfg.settings;
  tuEl('tuRounds').value = S.rounds;
  tuEl('tuFlowRounds').value = S.flow_rounds;
  tuEl('tuArmOrder').value = S.arm_order;
  tuEl('tuLegTimeout').value = S.leg_timeout_s;
  tuEl('tuArriveTol').value = Math.round(S.arrive_tol_m * 100);
  tuEl('tuArriveTolDeg').value = S.arrive_tol_deg;
  tuEl('tuArriveRetries').value = S.arrive_retries;
  // 沿轨模式/速度比例: 与 🚗底盘页同一份记忆(那两个下拉在页面加载时已按记忆填好)
  const nav = tuEl('chNavMode'), spd = tuEl('chSpeedRatio');
  tuEl('tuNavMode').value = nav ? nav.value : String(S.nav_mode);
  tuEl('tuSpeedRatio').value = spd ? spd.value : String(S.speed_ratio);
  // 到点减速: 同样与底盘页共用一组记忆(那边加载时已按记忆填好)
  const sOn = tuEl('chSlowDown'), sD = tuEl('chSlowDist'), sV = tuEl('chSlowSpeed');
  tuEl('tuSlowDown').checked = sOn ? sOn.checked : !!S.slowdown;
  tuEl('tuSlowDist').value = sD ? sD.value : String(S.slow_dist ?? 0.5);
  tuEl('tuSlowSpeed').value = sV ? sV.value : String(S.slow_speed ?? 0.2);
  // 到站重定位(站名下拉在 tuRenderRoute → tuFillReloc 里按路线重建,这里只填数值)
  tuEl('tuRelocHalf').value = S.reloc_half_m ?? 2;
  tuEl('tuRelocTimeout').value = S.reloc_timeout_s ?? 20;
}
// 到站重定位的站名下拉:选项 = 路线里的各站(按名字,星标编辑后 id 会变)
function tuFillReloc() {
  const sel = tuEl('tuRelocStation');
  const S = (tuCfg && tuCfg.settings) || {};
  const names = [...new Set(tuRoute().map(s => String(s.name || '').trim()).filter(Boolean))];
  sel.innerHTML = '';
  const off = document.createElement('option');
  off.value = '';
  off.textContent = names.length ? '关 — 不做' : '关 — (路线为空)';
  sel.appendChild(off);
  for (const n of names) {
    const o = document.createElement('option');
    o.value = n;
    o.textContent = `到 ${n} 时`;
    sel.appendChild(o);
  }
  if (S.reloc_station && !names.includes(S.reloc_station)) {
    // 配置的站已不在路线里:如实显示(启动协作时后端会给警告),别悄悄清掉
    const o = document.createElement('option');
    o.value = S.reloc_station;
    o.textContent = `到 ${S.reloc_station} 时(已不在路线里)`;
    sel.appendChild(o);
  }
  sel.value = S.reloc_station || '';
}
function tuSettingsFromForm() {
  return {
    rounds: parseInt(tuEl('tuRounds').value, 10),
    flow_rounds: parseInt(tuEl('tuFlowRounds').value, 10),
    arm_order: tuEl('tuArmOrder').value,
    nav_mode: parseInt(tuEl('tuNavMode').value, 10) || 0,
    speed_ratio: parseFloat(tuEl('tuSpeedRatio').value) || 1,
    slowdown: tuEl('tuSlowDown').checked,
    slow_dist: Math.max(0.05, Math.min(3, parseFloat(tuEl('tuSlowDist').value) || 0.5)),
    slow_speed: Math.max(0.05, Math.min(1, parseFloat(tuEl('tuSlowSpeed').value) || 0.2)),
    leg_timeout_s: parseInt(tuEl('tuLegTimeout').value, 10),
    arrive_tol_m: (parseFloat(tuEl('tuArriveTol').value) || 5) / 100,
    arrive_tol_deg: parseFloat(tuEl('tuArriveTolDeg').value),
    arrive_retries: parseInt(tuEl('tuArriveRetries').value, 10),
    reloc_station: tuEl('tuRelocStation').value || '',
    reloc_half_m: Number.isFinite(parseFloat(tuEl('tuRelocHalf').value))
      ? Math.max(0, Math.min(10, parseFloat(tuEl('tuRelocHalf').value))) : 2,   // 清空=回到默认 2m
    reloc_timeout_s: Math.max(5, Math.min(120, parseInt(tuEl('tuRelocTimeout').value, 10) || 20)),
  };
}
function tuSettingsChanged() {
  if (!tuCfg || tuActive()) return;
  tuSave({ settings: tuSettingsFromForm() }).then(() => {
    // 重定位的可信区域画在 🚗底盘页地图上(橙色虚线框):保存完成后重取工件,让框跟着动
    if (chArtifacts) API.chArtifacts().then(d => { chArtifacts = d; }).catch(() => {});
  });
  // 同步到底盘页的记忆与下拉,两边保持一致
  const nav = tuEl('chNavMode'), spd = tuEl('chSpeedRatio');
  localStorage.setItem('chNavMode', tuEl('tuNavMode').value);
  localStorage.setItem('chSpeedRatio', tuEl('tuSpeedRatio').value);
  if (nav) nav.value = tuEl('tuNavMode').value;
  if (spd) spd.value = tuEl('tuSpeedRatio').value;
  // 到点减速同步到底盘页(同一份记忆)
  const sOn = tuEl('chSlowDown'), sD = tuEl('chSlowDist'), sV = tuEl('chSlowSpeed');
  if (sOn) sOn.checked = tuEl('tuSlowDown').checked;
  if (sD) sD.value = tuEl('tuSlowDist').value;
  if (sV) sV.value = tuEl('tuSlowSpeed').value;
  localStorage.setItem('chSlowDown', tuEl('tuSlowDown').checked ? '1' : '0');
  localStorage.setItem('chSlowDist', tuEl('tuSlowDist').value);
  localStorage.setItem('chSlowSpeed', tuEl('tuSlowSpeed').value);
}

// ---- 路线 ----
function tuRenderRoute() {
  tuFillReloc();                      // 路线(站名)变了,到站重定位的下拉跟着重建
  const box = tuEl('tuRoute');
  box.innerHTML = '';
  const st = tuRoute();
  if (!st.length) {
    box.innerHTML = '<p class="tu-note">路线为空:从上方把星标入队,或点「恢复默认路线」。</p>';
    tuLock(tuActive());
    return;
  }
  const cur = tuActive() ? (tuLast.idx || 0) : 0;
  const tbl = document.createElement('table');
  tbl.className = 'tu-route';
  const head = tbl.createTHead().insertRow();
  ['#', '点位', '坐标 / 朝向', '跑流水线', '到点转向', '排序'].forEach(h => {
    const th = document.createElement('th');
    th.textContent = h;
    head.appendChild(th);
  });
  const body = tbl.createTBody();
  st.forEach((s, i) => {
    const tr = body.insertRow();
    if (i + 1 === cur) tr.className = 'tu-cur';
    tr.insertCell().textContent = String(i + 1);
    tr.insertCell().textContent = s.name;
    const c = tr.insertCell();
    c.className = 'c';
    c.textContent = `${(+s.x).toFixed(2)}, ${(+s.y).toFixed(2)}`
      + (s.yaw != null ? ` ↣ ${Math.round(s.yaw * 180 / Math.PI)}°` : '');
    const mkChk = (key, title) => {
      const cb = document.createElement('input');
      cb.type = 'checkbox';
      cb.checked = !!s[key];
      cb.className = 'tu-lock';
      cb.title = title;
      cb.addEventListener('change', () => { s[key] = cb.checked; tuSave({ stations: st }); });
      tr.insertCell().appendChild(cb);
    };
    mkChk('work', '到站后是否跑流水线(只停靠的站不勾)');
    mkChk('turn', '到点是否转到星标记录的朝向');
    const ops = tr.insertCell();
    const mk = (txt, bound, fn, title) => {
      const b = document.createElement('button');
      b.textContent = txt;
      b.className = 'tu-lock' + (bound ? ' tu-bound' : '');
      if (bound) b.disabled = true;
      if (title) b.title = title;
      b.addEventListener('click', fn);
      ops.appendChild(b);
    };
    mk('▲', i === 0, () => { [st[i - 1], st[i]] = [st[i], st[i - 1]]; tuSave({ stations: st }); });
    mk('▼', i === st.length - 1, () => { [st[i + 1], st[i]] = [st[i], st[i + 1]]; tuSave({ stations: st }); });
    mk('✖', false, () => { st.splice(i, 1); tuSave({ stations: st }); }, '从路线移除(不删星标)');
  });
  box.appendChild(tbl);
  tuLock(tuActive());
}
function tuPoiName(p) {
  return String(((p.metadata || {}).display_name) || p.id || '').trim();
}
// 拉星标列表并重建下拉框。keepSel=true 时保留原来选中的星标 —— 重建会把选中
// 重置回第一项;星标被编辑后 id 会变(编辑=删旧建新),所以按名字对。
async function tuLoadPois(keepSel) {
  const sel = tuEl('tuPoiSel');
  const prev = keepSel && sel.selectedOptions[0] ? (sel.selectedOptions[0].dataset.name || '') : '';
  try {
    const d = await API.chPois();
    tuPois = Array.isArray(d.pois) ? d.pois : [];
  } catch { tuPois = []; }
  sel.innerHTML = '';
  if (!tuPois.length) {
    sel.innerHTML = '<option value="">(底盘未连接,或底盘上没有星标)</option>';
    return tuPois;
  }
  tuPois.forEach(p => {
    const o = document.createElement('option');
    const pose = p.pose || {};
    const name = tuPoiName(p);
    o.value = p.id;
    o.dataset.name = name;
    o.textContent = `${name}  (${fmt(pose.x, 2)}, ${fmt(pose.y, 2)})`;
    if (prev && name === prev) o.selected = true;
    sel.appendChild(o);
  });
  return tuPois;
}
async function tuRouteAddPoi() {
  const sel = tuEl('tuPoiSel');
  const picked = sel.selectedOptions[0];
  if (!picked || !picked.value) {
    // 下拉还是占位项: 多半是底盘刚连上、列表没刷新 —— 补刷一次再让用户选
    const fresh = await tuLoadPois();
    toast(fresh.length ? '星标列表已刷新,请在下拉里选一个星标再入队'
                       : '没有可入队的星标(先连接底盘)', 'error');
    return;
  }
  // 先记下选中的是谁,再去刷新列表(拿最新坐标)。刷新会重建下拉框、把选中重置回
  // 第一项(000)—— 刷完再读就永远入队第一个星标。
  const name = picked.dataset.name || '';
  const pois = await tuLoadPois(true);
  const p = pois.find(x => x.id === picked.value) || pois.find(x => tuPoiName(x) === name);
  if (!p) { toast(`星标「${name}」已不存在(列表已刷新)`, 'error'); return; }
  const pose = p.pose || {};
  const st = tuRoute();
  st.push({ name: tuPoiName(p), x: +pose.x, y: +pose.y,
            yaw: pose.yaw != null ? +pose.yaw : null, turn: true, work: true, source: 'poi' });
  tuSave({ stations: st });
}
function tuRouteAddPose() {
  if (!chLastPose || typeof chLastPose.x !== 'number') {
    toast('还没有底盘位姿数据(先连接底盘)', 'error');
    return;
  }
  const st = tuRoute();
  st.push({ name: `位姿${st.filter(s => s.source === 'pose').length + 1}`,
            x: +chLastPose.x.toFixed(3), y: +chLastPose.y.toFixed(3),
            yaw: +chLastPose.yaw.toFixed(3), turn: true, work: true, source: 'pose' });
  tuSave({ stations: st });
}
// 默认路线: 名字是数字的星标按数值排序 —— 0 号只停靠(开头一次、结尾一次),其余都跑流水线
function tuDefaultRoute(pois) {
  const named = pois.map(p => ({ name: tuPoiName(p), pose: p.pose || {} }))
    .filter(o => /^\d{1,3}$/.test(o.name))
    .sort((a, b) => parseInt(a.name, 10) - parseInt(b.name, 10));
  if (!named.length) return null;
  const zero = named.find(o => parseInt(o.name, 10) === 0);
  const mk = (o, work) => ({ name: o.name, x: +o.pose.x, y: +o.pose.y,
                             yaw: o.pose.yaw != null ? +o.pose.yaw : null,
                             turn: true, work, source: 'poi' });
  const route = [];
  if (zero) route.push(mk(zero, false));
  named.filter(o => parseInt(o.name, 10) !== 0).forEach(o => route.push(mk(o, true)));
  if (zero) route.push(mk(zero, false));
  return route;
}
async function tuRouteDefault() {
  const pois = await tuLoadPois();
  const route = tuDefaultRoute(pois);
  if (!route) { toast('底盘上没有名字是数字的星标(0~5),无法生成默认路线', 'error'); return; }
  if (tuRoute().length && !confirm('用默认路线(0→1…5→0)覆盖当前路线?')) return;
  tuSave({ stations: route });
  toast(`已生成默认路线: ${route.map(s => s.name).join('→')}`, 'success');
}

// ---- 姿态 ----
function tuRenderPoses() {
  const g = tuEl('tuPoseGrid');
  g.innerHTML = '';
  const poses = (tuCfg && tuCfg.poses) || {};
  [['arrive', '到位姿态', '到站后、流水线开工前'], ['leave', '离开姿态', '流水线完成后、行驶前']]
    .forEach(([which, wl, desc]) => {
      [['armleft', '左臂'], ['armright', '右臂']].forEach(([arm, al]) => {
        const p = (poses[which] || {})[arm];
        const cell = document.createElement('div');
        cell.className = 'tu-pose' + (p ? '' : ' empty');
        const title = document.createElement('div');
        title.className = 'title';
        title.textContent = `${wl} · ${al}`;
        const sub = document.createElement('span');
        sub.className = 'muted';
        sub.style.marginLeft = '6px';
        sub.textContent = desc;
        title.appendChild(sub);
        const info = document.createElement('div');
        info.className = 'muted tu-joints';
        info.textContent = p
          ? `${p.created || ''} · 关节° ${p.joints_deg.map(v => (+v).toFixed(1)).join(', ')}`
          : '未记录';
        const row = document.createElement('div');
        row.className = 'row';
        const mk = (txt, tip, fn) => {
          const b = document.createElement('button');
          b.textContent = txt;
          b.title = tip;
          b.className = 'tu-lock';
          b.addEventListener('click', fn);
          row.appendChild(b);
        };
        mk('📌 记录当前位', `把${al}当前关节位记为「${wl}」`, () => tuPoseRecord(which, arm, `${wl}·${al}`));
        mk('▶ 试走', `${al}现在走到「${wl}」(顶栏速度)`, () => tuPosePlay(which, arm, `${wl}·${al}`));
        mk('✕', '清除', () => tuPoseClear(which, arm, `${wl}·${al}`));
        cell.appendChild(title);
        cell.appendChild(info);
        cell.appendChild(row);
        g.appendChild(cell);
      });
    });
  tuLock(tuActive());
}
async function tuPoseRecord(which, arm, label) {
  if (((tuCfg.poses[which] || {})[arm]) && !confirm(`覆盖已记录的「${label}」?`)) return;
  try {
    const d = await API.tuPoseRecord(which, arm);
    tuCfg.poses = d.poses;
    tuRenderPoses();
    toast(`已记录 ${label}`, 'success');
  } catch (e) { toast('记录失败: ' + e.message, 'error'); }
}
async function tuPosePlay(which, arm, label) {
  const [wl, al] = label.split('·');
  if (!confirm(`${al}将走到「${wl}」(顶栏速度)。确认?`)) return;
  toast(`${label} 试走中…`);
  try {
    const r = await API.tuPosePlay(which, arm);
    toast(`${label} ${r.skipped ? '已在位' : '已到位'}(关节差 ${r.err_deg}°,${r.seconds}s)`, 'success');
  } catch (e) { toast('试走失败: ' + e.message, 'error'); }
}
async function tuPoseClear(which, arm, label) {
  if (!confirm(`清除「${label}」?`)) return;
  try {
    const d = await API.tuPoseClear(which, arm);
    tuCfg.poses = d.poses;
    tuRenderPoses();
  } catch (e) { toast('清除失败: ' + e.message, 'error'); }
}

// ---- 流水线方案 / 前置检查 ----
function tuRenderFlows(fl) {
  const sel = tuEl('tuFlowSel');
  sel.innerHTML = '';
  (fl.list || []).forEach(f => {
    const n = typeof f === 'string' ? f : f.name;
    const o = document.createElement('option');
    o.value = n;
    o.textContent = n;
    if (n === fl.active) o.selected = true;
    sel.appendChild(o);
  });
}
async function tuFlowSwitch() {
  const name = tuEl('tuFlowSel').value;
  if (!name) return;
  if (!confirm(`把激活的流水线方案切到「${name}」?\n(协作的所有站点都会跑它;流水线页同步切换)`)) {
    tuLoadConfig();
    return;
  }
  try {
    const d = await API.flFlowSwitch(name);
    if (typeof flRender === 'function') flRender(d);      // 流水线页同步刷新
    toast(`已切换到「${name}」`, 'success');
  } catch (e) { toast('切换失败: ' + e.message, 'error'); }
  tuLoadConfig();
}
// rd = {ok, missing[], warnings[]}: 页面加载时是静态项,点启动前是在线全量
function tuRenderStaticReady(rd) {
  const box = tuEl('tuFlowReady');
  box.innerHTML = '';
  if (rd && rd.ok) {
    const p = document.createElement('div');
    p.className = 'muted';
    p.textContent = '✔ 配置齐全(点「启动协作」时会再做一次在线检查: 连接/空闲/关节反馈/流水线前置)';
    box.appendChild(p);
  }
  (rd && rd.missing || []).forEach(m => {
    const d = document.createElement('div');
    d.className = 'tu-miss';
    d.textContent = '⛔ ' + m;
    box.appendChild(d);
  });
  (rd && rd.warnings || []).forEach(w => {
    const d = document.createElement('div');
    d.className = 'tu-warn';
    d.textContent = '⚠ ' + w;
    box.appendChild(d);
  });
}
async function tuLoadReadiness() {
  let rd;
  try { rd = await API.tuReadiness(); } catch (e) { return; }
  if (rd.flow) tuRenderFlows(rd.flow);
  tuRenderStaticReady(rd.tour);
}

// ---- 启停 ----
async function tuStart() {
  if (!tuCfg) return;
  const st = tuRoute();
  if (!st.length) { toast('路线为空', 'error'); return; }
  let rd;
  toast('前置检查中…');
  try { rd = await API.tuReadiness(); } catch (e) { toast('前置检查失败: ' + e.message, 'error'); return; }
  tuRenderStaticReady(rd.tour);
  if (!rd.tour.ok) {
    toast('前置检查未通过: ' + rd.tour.missing[0], 'error');
    tuEl('tuFlowReady').scrollIntoView({ behavior: 'smooth', block: 'center' });
    return;
  }
  const S = tuCfg.settings;
  const opt = id => tuEl(id).selectedOptions[0].textContent.trim();
  const stopOnly = !(S.flow_rounds > 0);          // 每站流水线轮次=0: 只到位不跑流水线
  const lines = [
    `路线: ${st.map(s => s.name + ((s.work && !stopOnly) ? '' : '(停靠)')).join(' → ')}`,
    (stopOnly
      ? `圈数 ${S.rounds || '∞'} · 只到位不跑流水线(所有站只停靠,双臂保持收好)`
      : `圈数 ${S.rounds || '∞'} · 每站流水线 ${S.flow_rounds} 轮 · 方案「${(rd.flow && rd.flow.active) || '-'}」`),
    `导航: ${opt('tuNavMode')} / ${opt('tuSpeedRatio')}`
      + (S.slowdown ? ` / 🐌 到点减速(离站 ${S.slow_dist}m 内降到 ${S.slow_speed}m/s)` : ''),
    ...rd.tour.warnings.map(w => '⚠ ' + w),
    '',
    '双臂会先摆到离开姿态(不在位时),然后出发。确认启动?',
  ];
  if (!confirm(lines.join('\n'))) return;
  try {
    await API.tuStart({ nav_mode: parseInt(tuEl('tuNavMode').value, 10) || 0,
                        speed_ratio: parseFloat(tuEl('tuSpeedRatio').value) || 1,
                        slowdown: tuEl('tuSlowDown').checked,
                        slow_dist: Math.max(0.05, Math.min(3, parseFloat(tuEl('tuSlowDist').value) || 0.5)),
                        slow_speed: Math.max(0.05, Math.min(1, parseFloat(tuEl('tuSlowSpeed').value) || 0.2)) });
    toast('协作已启动', 'success');
  } catch (e) { toast('启动失败: ' + e.message, 'error'); }
  tuPoll(true);
}
async function tuResume(action) {
  const d = TU_ACTIONS[action];
  if (d && d.q && !confirm(d.q)) return;
  try {
    // 暂停面板里的「终止」直接走终止接口(与上方的 ■终止 按钮同一条路),
    // 不经"恢复动作"接口 —— 终止不是恢复
    const r = (action === 'terminate') ? await API.tuTerminate() : await API.tuResume(action);
    toast(r.note || ('已提交: ' + (d ? d.t : action)), 'success');
  } catch (e) { toast('操作被拒绝: ' + e.message, 'error'); }
  tuPoll(true);
}
function tuChassisConnect() {
  // 复用 🚗底盘页的连接逻辑(状态徽标/地图/轮询都在那边),沿用那边记住的 IP/端口
  const host = tuEl('chassisHost'), port = tuEl('chassisPort');
  const h = localStorage.getItem('chassisHost'), p = localStorage.getItem('chassisPort');
  if (h) host.value = h;
  if (p) port.value = p;
  tuEl('btnChConn').click();
  setTimeout(() => { tuPoll(true); tuLoadPois(); }, 900);
}

// ---- 轮询 / 日志 ----
async function tuPoll() {
  if (tuPolling) return;                  // 协作在跑/暂停时每秒刷,停后多刷 3 拍收尾
  tuPolling = true;
  let idle = 0;
  try {
    while (true) {
      let s = null;
      try { s = await API.tuStatus(); } catch {}
      if (s) tuRenderStatus(s);
      if (tuActive()) idle = 0; else if (++idle > 2) break;
      await new Promise(res => setTimeout(res, 1000));
    }
  } finally { tuPolling = false; }
}
async function tuLoadLogs() {
  let d;
  try { d = await API.tuLogs(); } catch { return; }
  const files = d.files || [];
  tuEl('tuLogs').innerHTML = files.length
    ? files.map(f => `<div><a href="/api/tour/logs/download?file=${encodeURIComponent(f.name)}" download>${f.name}</a> <span class="muted">${f.mtime} · ${f.size}B</span></div>`).join('')
    : '<p class="tu-note">暂无日志文件</p>';
}
function tuRefresh() {
  tuLoadConfig();
  tuLoadPois();
  tuLoadReadiness();
  tuPoll();
}
async function tuInit() {
  if (!await tuLoadConfig()) { tuPoll(); return; }
  if (!tuRoute().length) {                // 首次使用: 按星标 0~5 生成默认路线
    const route = tuDefaultRoute(await tuLoadPois());
    if (route && route.some(s => s.work)) {
      await tuSave({ stations: route });
      toast('路线为空,已按星标生成默认路线 0→1→2→3→4→5→0(可调整)', 'success');
    }
  }
  tuLoadReadiness();
  tuPoll();
}

tuEl('tuStart').addEventListener('click', tuStart);
tuEl('tuPause').addEventListener('click', async () => {
  try { const r = await API.tuPause(); toast(r.note || '已请求暂停', 'success'); }
  catch (e) { toast('暂停失败: ' + e.message, 'error'); }
  tuPoll();
});
tuEl('tuTerminate').addEventListener('click', async () => {
  if (!confirm(TU_ACTIONS.terminate.q)) return;
  try { const r = await API.tuTerminate(); toast(r.note || '已请求终止', 'success'); }
  catch (e) { toast('终止失败: ' + e.message, 'error'); }
  tuPoll();
});
tuEl('tuChassisConnect').addEventListener('click', tuChassisConnect);
tuEl('tuRouteAddPoi').addEventListener('click', tuRouteAddPoi);
tuEl('tuRouteAddPose').addEventListener('click', tuRouteAddPose);
tuEl('tuRouteDefault').addEventListener('click', tuRouteDefault);
tuEl('tuFlowSel').addEventListener('change', tuFlowSwitch);
tuEl('tuOpenFlow').addEventListener('click', () => {
  const t = document.querySelector('.tab[data-tab="flow"]');
  if (t) t.click();
});
tuEl('tuRefreshLogs').addEventListener('click', tuLoadLogs);
['tuRounds', 'tuFlowRounds', 'tuArmOrder', 'tuLegTimeout', 'tuArriveTol',
 'tuArriveTolDeg', 'tuArriveRetries', 'tuNavMode', 'tuSpeedRatio',
 'tuSlowDown', 'tuSlowDist', 'tuSlowSpeed',
 'tuRelocStation', 'tuRelocHalf', 'tuRelocTimeout']
  .forEach(id => tuEl(id).addEventListener('change', tuSettingsChanged));
{
  const det = tuEl('tuLogs').closest('details');       // 展开日志详情时拉一次列表
  if (det) det.addEventListener('toggle', () => { if (det.open) tuLoadLogs(); });
}
tuInit();

// ===== 启动 =====
API.health().then(h => {
  if (h.robot_connected) {
    $connStatus.textContent = '已连接';
    $connStatus.className = 'badge on';
    startStatusStream();
  }
  if (h.chassis_connected) {
    $chStatus.textContent = '已连接';
    $chStatus.className = 'badge on';
    startChassisLoop();
    refreshMap();
  }
  if (h.ik_helper_present) refreshIkBadge();
}).catch(() => {});

jtRefresh(); ctRefresh(); buildJogTable();
window.addEventListener('beforeunload', () => { stopAllCameras(); });
