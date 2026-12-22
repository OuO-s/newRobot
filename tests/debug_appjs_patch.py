# -*- coding: utf-8 -*-
"""app.js 补丁: 流水线「点位调试」(2026-12-22)的前端(后端 flow_debug.py)。

由 tests/js_safe_edit.py 执行(改临时文件 → node 真编译 → 原子替换):
    /usr/bin/python3 tests/js_safe_edit.py tests/debug_appjs_patch.py
这里对变量 s(app.js 全文)做插入,每处都断言锚点命中次数;打过一次再打会直接拒绝。

加了什么:
  API      flDbgStart / Goto / Stop / Exit / Adopt / Status
  路点行   flDbgBits: 会话就绪时每个路点行追加「到这」+ 含启动 Δ 的实跑坐标;
           行上带 data-wp(臂停在这个点上时高亮)。放在「双仓示教」代码段里 ——
           前端回归按文本锚点切这一段,放外面桩里就成了未定义
  覆盖     确认文案后缀 flDbgNote(调试中=已扣 Δ;没进调试但本臂会做 PBVS=提醒)
  调试栏   flDbgRender / flDbgLive / flDbgTick / flDbgHandle: 每臂一条
           (开始调试·带 PBVS / 不开 PBVS、重新定标、沿用右臂Δ、停、退出、点动、读数、日志)
  轮询     flDbgTick 每秒一拍(没有会话时 5 秒一次);会话形态变了才重画
旧后端(配置载荷里没有 debug 块): 整条栏不出、路点行不加东西。
补丁里只用 app.js 已有的字符(箭头 U+2192),不带新的 emoji。"""

assert "function flDbgRender" not in s, "app.js 已经打过点位调试补丁"


def once(marker: str) -> int:
    assert s.count(marker) == 1, f"锚点命中 {s.count(marker)} 次(应 1): {marker[:60]!r}"
    return s.index(marker)


def ins(pos: int, text: str) -> None:
    global s
    s = s[:pos] + text + s[pos:]


VS16_BEFORE = s.count("\ufe0f")

# ---- A1 API ----
a = "  flPlayStatus:  () => fetch('/api/flow/action/play/status').then(r => r.json()),\n"
ins(once(a) + len(a), r"""  // 点位调试(2026-12-22, 后端 flow_debug.py)
  flDbgStart:    (arm, pbvs) => post('/api/flow/debug/start', pbvs == null ? { arm } : { arm, pbvs }),
  flDbgGoto:     (arm, action, index, bin, low) => post('/api/flow/debug/goto', { arm, action, index, bin: bin || 'L', low: !!low }),
  flDbgStop:     (arm) => post('/api/flow/debug/stop', { arm }),
  flDbgExit:     (arm) => post('/api/flow/debug/exit', { arm }),
  flDbgAdopt:    (arm) => post('/api/flow/debug/adopt', { arm }),
  flDbgStatus:   () => fetch('/api/flow/debug/status').then(r => r.json()),
""")

# ---- A2 路点行的调试部分(必须落在「双仓示教」代码段里) ----
m = "// ---- 双仓示教(右臂 B3/B4/B5)"
pos = once(m)
ins(s.index("\n", pos) + 1, r"""// ---- 点位调试(2026-12-22)落在路点行上的部分: 「到这」按钮 + 含启动 Δ 的实跑位置 ----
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
""")

# ---- A3 双仓动作的路点行(flWpLine) ----
pos = once("function flWpLine(arm, name, w, label, i, bin, lo, hi, low) {")
ins(s.index("\n  return line;", pos) + 1, r"""  line.dataset.wp = `${name}|${bin}|${isLow ? 1 : 0}|${i}`;   // 点位调试: 臂停在这个点上时高亮
  const dbg = flDbgBits(arm, name, bin, isLow, i);
  if (dbg) line.innerHTML += dbg;
""")

# ---- A4 普通动作的路点行(flRenderActions 里内联的那份) ----
pos = once("function flRenderActions(arm, containerId, r) {")
pos = s.index("\n        sub.appendChild(line);", pos) + 1
ins(pos, r"""        line.dataset.wp = `${name}|L|0|${i}`;
        const dbg = flDbgBits(arm, name, 'L', false, i);
        if (dbg) line.innerHTML += dbg;
""")

# ---- A5 覆盖确认文案 ----
old = "if (!confirm(`用当前臂位姿覆盖 ${act} 的${where}点${i + 1}?(其余点不动)`)) return;"
once(old)
s = s.replace(old, "if (!confirm(`用当前臂位姿覆盖 ${act} 的${where}点${i + 1}?(其余点不动)` + flDbgNote(arm))) return;")

# ---- A6 「到这」分支(挂在既有的动作列表事件代理上) ----
a = "    } else if (op === 'vev' || op === 'vat' || op === 'vk') {\n"
ins(once(a), r"""    } else if (op === 'dbggo') {
      // 点位调试「到这」: 走到该点流水线实跑的位置并停住(后台执行, 1 秒轮询刷新读数)
      const r = await API.flDbgGoto(arm, act, +btn.dataset.index, bin, low);
      toast(r.note || '已出发', r.moved === false ? '' : 'success');
      flDbgTick();
""")

# ---- A7 flRender 末尾填调试栏 ----
a = "  flRenderActions('armleft', 'flActsLeft', r);\n"
ins(once(a), "  flDbgRender();\n")

# ---- A8 调试栏本体 + 轮询 ----
a = "document.getElementById('flRefresh').addEventListener('click', flRefresh);\n"
ins(once(a), r"""// ===== 点位调试(2026-12-22): 逐点停到含启动 Δ 的实跑位置 → 微调 → 扣 Δ 记录 =====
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
""")

# ---- A9 启动轮询 ----
a = "flPoll();      // 页面加载即拉一次(可能上次流水线还在跑)\n"
ins(once(a) + len(a), "flDbgTick(); setInterval(flDbgTick, 1000);   // 点位调试状态(没有会话时 5 秒一拍)\n")

VS16_AFTER = s.count("\ufe0f")
assert VS16_AFTER == VS16_BEFORE, f"VS16 计数变了({VS16_BEFORE} → {VS16_AFTER}): 补丁带进了不稳定的 emoji"
for name in ("flDbgRender", "flDbgLive", "flDbgTick", "flDbgHandle", "flDbgBits", "flDbgNote"):
    assert s.count(f"function {name}(") == 1, name
